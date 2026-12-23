"""Run the published SONIC kinematic planner and motion tracker from live rack commands."""

import argparse
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from . import sonic
from .physics import RackJob

PLANNER_SHA = "39b553e197f62f077975ba38512bc04781a3fc37c2af7c6756e04629f760edea"


STOP_REPLAN = os.environ.get('TRIM_STOP_REPLAN') == '1'


class SonicRackLocomotion:
    """Translate current navigation twist to the reference generator; drive leg motors."""

    def __init__(self, job, directory):
        import onnxruntime as ort

        self.job = job
        self.tracker = sonic.SonicTracker(job.model, directory)
        path = Path(directory) / "planner_sonic.onnx"
        if not path.exists() or sonic.file_sha256(path) != PLANNER_SHA:
            raise ValueError("Missing verified planner_sonic.onnx. Run with --fetch.")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 4
        opts.inter_op_num_threads = 1
        self.planner = ort.InferenceSession(
            str(path), opts, providers=["CPUExecutionProvider"]
        )
        self.reference = None
        self.age = 0
        self.plans = 0
        self.mode = 0
        self.peak_requested_speed = 0.0
        self.job.kp[job.leg_a] = sonic.KP[:12]
        self.job.kd[job.leg_a] = sonic.KD[:12]
        self.job._leg = self.command

    # DEVELOPMENT (TRIM_STAND_HEADING_HOLD): policy-side heading the facing is held to. None = the sim yaw (unchanged).
    heading_hold = None

    def motion_request(self, twist, speed, yaw):
        mode = int(speed > (0.045 if self.mode == 1 else 0.075))
        face_yaw = yaw if self.heading_hold is None else self.heading_hold
        return (
            mode,
            (max(0.10, min(0.6, speed)) if mode else -1),
            face_yaw + float(twist[2]) * 0.9,
        )

    def command(self, twist):
        job = self.job
        d = job.data
        state = self.tracker
        speed = np.linalg.norm(twist[:2])
        self.peak_requested_speed = max(self.peak_requested_speed, speed)
        attitude = sonic.rotation(d.qpos[3:7])
        yaw = np.arctan2(attitude[1, 0], attitude[0, 0])
        mode, requested_speed, face = self.motion_request(twist, speed, yaw)
        # v11 (TRIM_STOP_REPLAN=1, default off): a speed step of more than 0.2 m/s (the sideways leg to the stop) forces a replan on
        # that tick, so the new command is the one the controller follows from then on.
        stop_step = STOP_REPLAN and abs(float(speed) - getattr(self, '_last_speed', float(speed))) > 0.2
        self._last_speed = float(speed)
        replanned = self.reference is None or self.age >= 0.46 or mode != self.mode or stop_step
        # Logging only: what locomotion received this tick (the request it acts on until the next replan, 0.46 s).
        self.last_request = dict(twist=[float(x) for x in twist], speed=float(speed), mode=int(mode),
                                 requested=float(requested_speed), facing=float(face), replanned=bool(replanned))
        if replanned:
            previous = self.reference
            if previous is None:
                context = np.tile(
                    np.r_[0.0, 0.0, 0.76, d.qpos[3:7], d.qpos[state.qadr]], (4, 1)
                )
            else:
                indices = np.clip(
                    int(self.age * 30) + np.arange(4), 0, len(previous) - 1
                )
                context = previous[indices].copy()
                # Recenter the next horizon; absolute map position is unnecessary in G1 tracking mode.
                context[:, :2] -= context[:1, :2].copy()
            direction = attitude[:2, :2] @ twist[:2] / max(speed, 1e-6)
            tensors = {
                "context_mujoco_qpos": context[None].astype(np.float32),
                "target_vel": np.array([requested_speed], np.float32),
                "mode": np.array([mode], np.int64),
                "movement_direction": np.array([[*direction, 0]], np.float32),
                "facing_direction": np.array(
                    [[np.cos(face), np.sin(face), 0]], np.float32
                ),
                "random_seed": np.array([42], np.int64),
                "has_specific_target": np.zeros((1, 1), np.int64),
                "specific_target_positions": np.zeros((1, 4, 3), np.float32),
                "specific_target_headings": np.zeros((1, 4), np.float32),
                "allowed_pred_num_tokens": np.array([[1] * 6 + [0] * 5], np.int64),
                "height": np.array([-1], np.float32),
            }
            result, frames = self.planner.run(None, tensors)
            self.reference = result[0, : int(frames[0])].astype(float)
            self.age = 0.0
            self.mode = mode
            self.plans += 1
        ts = (self.age + np.arange(10) * 0.1) * 30
        x = np.clip(ts, 0, len(self.reference) - 1)
        a = x.astype(int)
        b = np.minimum(a + 1, len(self.reference) - 1)
        w = (x - a)[:, None]
        traj = self.reference
        q = (1 - w) * traj[a] + w * traj[b]
        vel = (traj[b, 7:] - traj[a, 7:]) * 30
        quat = q[:, 3:7]
        quat /= np.linalg.norm(quat, axis=1)[:, None]
        ref = q[:, 7:].copy()
        # Task coding controls the manipulator and fingers. Expose their real planned
        # targets to the whole-body model so its leg targets condition on the arm posture.
        ref[:, 12:] = job.targetq[state.act[12:]][None, :]
        vel[:, 12:] = 0.0
        state.update(d, ref, vel, quat)
        job.targetq[job.leg_a] = state.targets[:12]
        self.age += 0.02


def run(args):
    if args.fetch:
        sonic.ASSETS["planner_sonic.onnx"] = PLANNER_SHA
        sonic.fetch(args.models)
    job = RackJob(
        args.part, args.source, args.target, args.seed, use_navigation=args.navigation
    )
    if args.gait == "sonic-aisle":
        from .sonic_transfer import AisleSonic

        tracker = AisleSonic(job, args.models)
    else:
        tracker = SonicRackLocomotion(job, args.models)
    backend = None
    if args.device != "native":
        from .warp_backend import WarpStepper

        backend = WarpStepper(job.model, job.data, device=args.device)
        job.step_fn = backend
    guard = None
    if args.guard_n is not None:
        import mujoco

        from .contact_guard import FixtureContact, RackContactGuard

        if args.guard_n <= 0:
            raise ValueError("The force guard threshold must be positive.")
        guard = RackContactGuard(
            job, backend or mujoco.mj_step, args.guard_n, args.monitor_force
        )
        job.step_fn = guard
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "scene.xml").write_text(job.xml)
    q = []
    ctrl = []
    t = []
    ph = []

    def record():
        t.append(job.data.time)
        q.append(job.data.qpos.copy())
        ph.append(job.phase)
        ctrl.append(job.data.ctrl.copy())

    while True:
        d = job.data
        record()
        if len(t) == 1 or ph[-1] != ph[-2] or len(t) % 200 == 0:
            print(
                round(d.time, 3),
                job.phase,
                np.round(d.qpos[:3], 3),
                tracker.plans,
                flush=True,
            )
        if job.status != "running":
            break
        if guard:
            try:
                job.step()
            except FixtureContact:
                guard.unload(record)
        else:
            job.step()
    trace = out / "trajectory.npz"
    np.savez_compressed(trace, time=t, qpos=q, phase=ph, ctrl=ctrl)
    result = job.summary()
    result["scene_sha256"] = hashlib.sha256(job.xml.encode()).hexdigest()
    result["trajectory_sha256"] = hashlib.sha256(trace.read_bytes()).hexdigest()
    result.update(
        gait="NVIDIA GEAR-SONIC live planner, encoder and decoder",
        backend=backend.evidence() if backend else "MuJoCo native",
        navigation_input="map + AprilTags"
        if args.navigation
        else "simulator pose reference",
        sonic_weight_revision=sonic.MODEL_REV,
        planner_calls=tracker.plans,
        model_updates=tracker.tracker.calls,
        peak_requested_speed_m_s=float(tracker.peak_requested_speed),
    )
    if guard:
        result["force_guard"] = guard.write(out)
    if args.gait == "sonic-aisle":
        result["gait"] = "Unitree precision docking + SONIC loaded aisle"
        result["sonic_only_aisle_updates"] = tracker.full_sonic_updates
        result["sonic_only_bilateral_grip_samples"] = (
            tracker.loaded_sonic_bilateral_samples
        )
        result["sonic_only_aisle_displacement_m"] = tracker.sonic_distance
    if job.nav:
        result["apriltag_fixes"] = job.nav.fixes
        result["camera_frames"] = job.nav.frames
        job.nav.close()
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--guard-n",
        type=float,
        help="Interrupt rack commands above this simulated point-normal force in newtons.",
    )
    p.add_argument(
        "--monitor-force",
        action="store_true",
        help="Record threshold events while retaining the normal task policy.",
    )
    p.add_argument("--fetch", action="store_true")
    p.add_argument("--navigation", action="store_true")
    p.add_argument("--gait", default="sonic", choices=("sonic", "sonic-aisle"))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument(
        "--part",
        default="air_duct",
        choices=["air_duct", "a_pillar_trim", "sill_trim", "ribbed_cover"],
    )
    p.add_argument("--source", type=int, default=1, choices=range(3))
    p.add_argument("--target", type=int, default=1, choices=range(3))
    p.add_argument("--models", type=Path, default=sonic.HERE / ".sonic-models")
    p.add_argument("--out", type=Path, default=sonic.HERE / "results" / "sonic-rack")
    p.add_argument("--device", default="native")
    run(p.parse_args())
