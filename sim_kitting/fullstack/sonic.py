"""NVIDIA SONIC reference-motion tracking on the simulated 29-axis G1.

The pick-and-place code can provide a sequence of desired joint poses. The
network receives the desired motion and IMU/joint history and emits motor targets.
It never sets the robot's physical state after initialization.
"""

from __future__ import annotations

import argparse
import json
import os
import tempfile
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

import mujoco
import numpy as np

TO_CODE = np.array(
    [
        0,
        6,
        12,
        1,
        7,
        13,
        2,
        8,
        14,
        3,
        9,
        15,
        22,
        4,
        10,
        16,
        23,
        5,
        11,
        17,
        24,
        18,
        25,
        19,
        26,
        20,
        27,
        21,
        28,
    ]
)
FROM_CODE = np.argsort(TO_CODE)
HOME = np.array(
    [-0.312, 0, 0, 0.669, -0.363, 0] * 2
    + [0] * 3
    + [0.2, 0.2, 0, 0.6, 0, 0, 0, 0.2, -0.2, 0, 0.6, 0, 0, 0]
)
LEG = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
ARM = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
    "wrist_yaw",
)
NAMES = (
    [f"{s}_{j}_joint" for s in ("left", "right") for j in LEG]
    + [f"waist_{j}_joint" for j in ("yaw", "roll", "pitch")]
    + [f"{s}_{j}_joint" for s in ("left", "right") for j in ARM]
)
MOTOR_TYPES = np.array([2, 2, 1, 2, 0, 0] * 2 + [1, 0, 0] + [0, 0, 0, 0, 0, 3, 3] * 2)
ARMATURE = np.array([0.003609725, 0.010177520, 0.025101925, 0.00425])[MOTOR_TYPES]
EFFORT = np.array([25.0, 88.0, 139.0, 5.0])[MOTOR_TYPES]
STIFFNESS = ARMATURE * (2 * np.pi * 10) ** 2
DAMPING = ARMATURE * (2 * np.pi * 10) * 4
GAIN = np.ones(29)
GAIN[[4, 5, 10, 11, 13, 14]] = 2
KP, KD = STIFFNESS * GAIN, DAMPING * GAIN
SCALE = 0.25 * EFFORT / STIFFNESS
HERE = Path(__file__).resolve().parent
MODEL_REV = "6733128a3d8a523b1418b06bca3cdf61c8b0987f"
CODE_REV = "1e1ec4f5f27e6c3e03048f693bd7c60cce04afda"
ASSETS = {
    "model_encoder.onnx": "013ab0287236aa2721e13f1e936d699db982302d0de0bfcdae76d5c3245362d3",
    "model_decoder.onnx": "c7241a123eaa36b5d64bad19540efde93cac1ad443bd4572fd12ca99898118ed",
    "LICENSE": "24ab66be50d1aca4fc5e029ef76ce4ceaac6557ea21665caf4b140695a76ffee",
    "observation_config.yaml": "466d05947c78af6c76388adfb86e3a2a77b2a1d921a64883ed3d085ebf58de1b",
    "walking/body_pos.csv": "711ba143ef134e70c277b594a4f2206a227daf58c25c36b1b4f64f10e6954377",
    "walking/body_quat.csv": "ac868ecb5abfab8251563bec2e0eb3c46ff9200874c914cc2f6f981220da0d62",
    "walking/joint_pos.csv": "49aa248f12d69304a928191e9942ad3236991dc82bbf001e0ced9442d409a42f",
    "walking/joint_vel.csv": "ad103e8e4bacbb057461305ccd6cfb6aecbe86179b4077afd7ffdce1ad659b1a",
}


def file_sha256(path):
    digest = sha256()
    with Path(path).open("rb") as data:
        while block := data.read(1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def fetch(directory):
    directory = Path(directory)

    def load(item):
        name, digest = item
        dest = directory / name
        if dest.is_file() and file_sha256(dest) == digest:
            return
        dest.parent.mkdir(exist_ok=True, parents=True)
        base = f"https://huggingface.co/nvidia/GEAR-SONIC/resolve/{MODEL_REV}/"
        if name.startswith("walking/"):
            base = f"https://media.githubusercontent.com/media/NVlabs/GR00T-WholeBodyControl/{CODE_REV}/gear_sonic_deploy/reference/example/walking_quip_360_R_002__A428/"
        with (
            urlopen(base + dest.name, timeout=90) as response,
            tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as f,
        ):
            temporary = Path(f.name)
            try:
                while block := response.read(1024 * 1024):
                    f.write(block)
                f.flush()
                if file_sha256(temporary) != digest:
                    raise ValueError(f"Checksum failed for {name}")
                temporary.replace(dest)
            finally:
                temporary.unlink(missing_ok=True)

    with ThreadPoolExecutor(max_workers=4) as workers:
        list(workers.map(load, ASSETS.items()))


def rotation(q):
    flat = np.empty(9)
    mujoco.mju_quat2Mat(flat, np.asarray(q, float))
    return flat.reshape(3, 3)


class SonicTracker:
    def __init__(self, model, directory):
        import onnxruntime as ort

        self.qadr = np.array([model.joint(n).qposadr[0] for n in NAMES])
        self.vadr = np.array([model.joint(n).dofadr[0] for n in NAMES])
        self.act = np.array([model.actuator(n).id for n in NAMES])
        self.limits = model.jnt_actfrcrange[model.actuator_trnid[self.act, 0]]
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 2
        opts.inter_op_num_threads = 1
        self.networks = []
        for name in ("model_encoder.onnx", "model_decoder.onnx"):
            path = Path(directory) / name
            if file_sha256(path) != ASSETS[name]:
                raise ValueError("Unexpected SONIC weights: " + name)
            self.networks.append(
                ort.InferenceSession(
                    str(path), opts, providers=["CPUExecutionProvider"]
                )
            )
        self.history = deque(maxlen=10)
        self.action = np.zeros(29)
        self.targets = HOME.copy()
        self.calls = 0
        # Experiment knob (default off): hide selected joint groups from the
        # proprioceptive history (position error 0, velocity 0, last action 0).
        # NAMES order: 0-11 legs, 12-14 waist, 15-28 arms. Carry uses
        # TRIM_SONIC_BLIND=arms_waist to show HOME-equivalent arm/waist channels.
        blind = os.environ.get("TRIM_SONIC_BLIND", "")
        groups = {"arms": range(15, 29), "waist": range(12, 15)}
        raw = np.zeros(29, bool)
        for name in blind.replace("_", " ").split():
            for k in groups.get(name, ()):
                raw[k] = True
        self.blind = raw[TO_CODE]
        # Observation shaping (experiment, default 1.0 = off): arm/waist position, velocity and last
        # action are scaled by alpha in the proprioceptive history, i.e. observed = HOME + alpha*(actual-HOME).
        # Per-group override: TRIM_SONIC_ALPHA_ARMS (both arms), _LEFT, _RIGHT, _WAIST; each falls back to TRIM_SONIC_ALPHA.
        base = float(os.environ.get("TRIM_SONIC_ALPHA", "1.0"))
        left, right = list(range(15, 22)), list(range(22, 29))
        per = np.ones(29)
        per[12:] = base                                # waist and arms; legs stay at 1 (reviewer MEDIUM)
        arms = float(os.environ.get("TRIM_SONIC_ALPHA_ARMS", base))
        per[left + right] = arms
        per[left] = float(os.environ.get("TRIM_SONIC_ALPHA_LEFT", arms))
        per[right] = float(os.environ.get("TRIM_SONIC_ALPHA_RIGHT", arms))
        per[groups["waist"]] = float(os.environ.get("TRIM_SONIC_ALPHA_WAIST", base))
        self.alpha_per_joint = per[TO_CODE]
        self.alpha = 1.0 if np.all(self.alpha_per_joint == 1.0) else -1.0

    def update(self, data, reference_joints, reference_vel, reference_quats):
        """Expect ten future frames, 0.1 s apart, joints in named G1 hardware order."""
        relative = rotation(data.qpos[3:7]).T
        ref_orient = np.array(
            [(relative @ rotation(q))[:, :2] for q in reference_quats]
        )
        # Official default observation YAML, G1 mode (0). Non-G1 encoders stay zero.
        x = np.zeros(1762, np.float32)
        x[4:294] = reference_joints[:, TO_CODE].ravel()
        x[294:584] = reference_vel[:, TO_CODE].ravel()
        x[601:661] = (
            ref_orient.ravel()
        )  # root heights (11) and single-frame rotation (6) precede this field
        pos = (data.qpos[self.qadr] - HOME)[TO_CODE]
        vel = data.qvel[self.vadr][TO_CODE]
        act = self.action.copy()
        if self.alpha != 1.0:
            scale = self.alpha_per_joint
            pos, vel, act = pos * scale, vel * scale, act * scale
        if self.blind.any():
            pos = np.where(self.blind, 0.0, pos)
            vel = np.where(self.blind, 0.0, vel)
            act = np.where(self.blind, 0.0, act)
        seq = (
            data.qvel[3:6].copy(),
            pos,
            vel,
            act,
            relative @ np.array([0.0, 0.0, -1.0]),
        )
        if not self.history:
            self.history.extend([seq] * 9)
        self.history.append(seq)
        enc, dec = self.networks
        latent = enc.run(None, {"obs_dict": x[None, :]})[0][0]
        blocks = [np.asarray(component).ravel() for component in zip(*self.history)]
        obs = np.concatenate([latent, *blocks]).astype(np.float32)[None, :]
        self.action = dec.run(None, {"obs_dict": obs})[0][0]
        if not np.isfinite(self.action).all():
            raise FloatingPointError("Nonfinite SONIC action")
        self.targets = HOME + self.action[FROM_CODE] * SCALE
        self.calls += 1
        self.last_inputs = (reference_joints, reference_vel, reference_quats)   # S0-17: logged with the targets (TRIM_SONIC_LOG), no effect on the command

    def apply(self, data):
        torque = KP * (self.targets - data.qpos[self.qadr]) - KD * data.qvel[self.vadr]
        data.ctrl[self.act] = np.clip(torque, self.limits[:, 0], self.limits[:, 1])


def walking_trial(directory, output, device):
    from .physics import RackJob

    job = RackJob()
    m, d = job.model, job.data
    tracker = SonicTracker(m, directory)

    def motion(name):
        return np.loadtxt(
            Path(directory) / "walking" / f"{name}.csv", delimiter=",", skiprows=1
        )

    position, velocity = (
        motion("joint_pos")[:, FROM_CODE],
        motion("joint_vel")[:, FROM_CODE],
    )
    quat = motion("body_quat")[:, :4]
    pelvis = motion("body_pos")[:, :3]
    # Set the initial state once. The walk is run in the open floor area of the rack scene.
    d.qpos[tracker.qadr] = position[0]
    d.qpos[:2] = [-1.5, -1.0]
    d.qpos[2] = pelvis[0, 2]
    d.qpos[3:7] = quat[0]
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    integrator = mujoco.mj_step
    if device != "native":
        from .warp_backend import WarpStepper

        integrator = WarpStepper(m, d, device=device)
    root_start = d.qpos[:3].copy()
    times = []
    qs = []
    min_z = d.qpos[2]
    ref_errors = []
    feet = [m.body(s + "_ankle_roll_link").id for s in ("left", "right")]
    landings = np.zeros(2, dtype=int)
    air = np.zeros(2)
    for frame in range(len(position)):
        indices = np.minimum(frame + np.arange(10) * 5, len(position) - 1)
        tracker.update(d, position[indices], velocity[indices], quat[indices])
        for _ in range(10):
            tracker.apply(d)
            integrator(m, d)
        grounded = np.zeros(2, dtype=bool)
        for contact in d.contact:
            a, b = contact.geom
            if job.floor in (a, b):
                limb = m.geom_bodyid[a if b == job.floor else b]
                if limb in feet:
                    grounded[feet.index(limb)] = True
        landings += grounded & (air > 0.04)
        air = np.where(grounded, 0, air + 0.02)
        times.append(float(d.time))
        qs.append(d.qpos.copy())
        min_z = min(min_z, d.qpos[2])
        ref_errors.append(
            float(np.sqrt(np.mean((d.qpos[tracker.qadr] - position[frame]) ** 2)))
        )
        if d.qpos[2] < 0.5:
            break
    out = Path(output)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out / "trajectory.npz",
        time=times,
        qpos=qs,
        phase=["SONIC motion tracking"] * len(qs),
    )
    (out / "scene.xml").write_text(job.xml)
    result = {
        "controller": "NVIDIA GEAR-SONIC encoder + decoder",
        "model_revision": MODEL_REV,
        "reference_revision": CODE_REV,
        "clip": "walking_quip_360_R_002__A428",
        "provider": "ONNX Runtime CPU",
        "policy_updates": tracker.calls,
        "backend": "MuJoCo native" if device == "native" else integrator.evidence(),
        "elapsed_sim_s": float(d.time),
        "expected_sim_s": 0.02 * len(position),
        "min_pelvis_z_m": float(min_z),
        "fall": bool(min_z < 0.5),
        "horizontal_displacement_m": float(np.linalg.norm(d.qpos[:2] - root_start[:2])),
        "left_right_landings": landings.tolist(),
        "joint_tracking_rmse_rad": float(np.sqrt(np.mean(np.square(ref_errors)))),
        "completed_upright": bool(min_z >= 0.5 and tracker.calls == len(position)),
        "scope": "Unloaded reference motion on the same free-base G1 and rack floor. No cargo or rack manipulation in this qualification.",
    }
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--models", type=Path, default=HERE / ".sonic-models")
    p.add_argument("--fetch", action="store_true")
    p.add_argument("--device", default="native")
    p.add_argument("--out", type=Path, default=HERE / "results" / "sonic-walk")
    args = p.parse_args()
    if args.fetch:
        fetch(args.models)
    walking_trial(args.models, args.out, args.device)
