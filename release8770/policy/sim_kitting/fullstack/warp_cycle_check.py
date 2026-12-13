"""Compare 500 Hz device torques with the joint PD law on a two-link gravity-loaded arm."""

import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

from .warp_backend import WarpStepper
from .warp_cycle import WarpTorqueCycle


def check(output, fused=False):
    xml = """<mujoco><option timestep=".002" gravity="0 0 -9.81"
      integrator="implicitfast" solver="Newton" cone="elliptic"/>
      <worldbody><body name="base"><joint name="base" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 .13 0 0" size=".025" mass=".4"/>
      <body pos=".13 0 0"><joint name="end" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 .105 0 0" size=".02" mass=".3"/>
      </body></body></worldbody><actuator><motor joint="base"/><motor joint="end"/></actuator></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    devices = []
    for typ in (WarpStepper, WarpTorqueCycle):
        d = mujoco.MjData(m)
        d.qpos[:] = [0.1, -0.2]
        mujoco.mj_forward(m, d)
        job = SimpleNamespace(
            model=m,
            data=d,
            kp=np.array([4.0, 2.5]),
            kd=np.array([0.09, 0.03]),
            qadr=np.array([0, 1]),
            dadr=np.array([0, 1]),
            upper=np.array([1]),
            robot_limits=np.array([[-1.0, 1.0], [-0.6, 0.6]]),
            targetq=np.zeros(2),
        )
        b = (
            typ(job, device="cuda:0", fused=fused)
            if typ is WarpTorqueCycle
            else typ(m, d, device="cuda:0")
        )
        devices.append((b, job))
    qerrors, v_errors, torque_errors = [], [], []
    for tick in range(40):
        targets = np.array([0.3 * np.sin(0.18 * tick), -0.35 * np.cos(0.13 * tick)])
        for b, j in devices:
            j.targetq[:] = targets
            if isinstance(b, WarpTorqueCycle):
                b.control_cycle(j)
            else:
                for substep in range(10):
                    j.data.ctrl[:] = (
                        j.kp * (j.targetq - j.data.qpos) - j.kd * j.data.qvel
                    )
                    j.data.ctrl[j.upper] += j.data.qfrc_bias[j.upper]
                    j.data.ctrl[:] = np.clip(
                        j.data.ctrl, j.robot_limits[:, 0], j.robot_limits[:, 1]
                    )
                    b(m, j.data)
        a, b = (j.data for _, j in devices)
        qerrors.append(np.max(abs(a.qpos - b.qpos)))
        v_errors.append(np.max(abs(a.qvel - b.qvel)))
        torque_errors.append(np.max(abs(a.ctrl - b.ctrl)))
    out = {
        "fused_inertia_solve": fused,
        "sim_seconds": float(a.time),
        "integration_steps_per_backend": devices[0][0].steps,
        "device": devices[-1][0].device.name,
        "max_angle_rad": float(max(qerrors)),
        "max_velocity_rad_s": float(max(v_errors)),
        "max_actuator_torque_nm": float(max(torque_errors)),
    }
    out["pass"] = bool(
        out["max_angle_rad"] < 0.0002 and out["max_actuator_torque_nm"] < 0.0002
    )
    Path(output).write_text(json.dumps(out, indent=2) + "\n")
    print(out, flush=True)
    if not out["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--out", required=True)
    arg.add_argument("--fused", action="store_true")
    args = arg.parse_args()
    check(args.out, args.fused)
