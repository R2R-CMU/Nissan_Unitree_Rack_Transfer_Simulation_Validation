"""Measure the two insertion checks from a frozen robot-only sensor replay."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

from sim_kitting.fullstack import onboard_replay


def trace_run(folder):
    factory = onboard_replay.sensor_policy
    samples = []

    def instrument(*args):
        policy = factory(*args)
        update = policy.update
        commanded = mujoco.MjData(policy.model)

        def observe(sample, frames):
            phase = policy.phase
            command = update(sample, frames)
            if phase == policy.phase == 'insert' and policy.target_hand is not None:
                measured = policy._in_map(policy.data.site_xpos[policy.tool_id])
                error = measured - policy.target_hand
                commanded.qpos[:] = policy.data.qpos
                commanded.qpos[policy.arm_q] = policy.targetq[policy.arm_a]
                mujoco.mj_kinematics(policy.model,commanded)
                commanded_error = policy._in_map(commanded.site_xpos[policy.tool_id]) - policy.target_hand
                arm_ids = policy.model.actuator_trnid[policy.arm_a,0]
                angles = policy.targetq[policy.arm_a]
                margins = np.minimum(angles-policy.limits[:,0],policy.limits[:,1]-angles)
                samples.append(dict(t=round(policy.clock,3), age=round(policy.stage_age,3),
                                    base_x=round(float(policy.pose_estimate[0]),4),
                                    error_mm=np.round(error*1000,1).tolist(),
                                    wrist_error_mm=round(float(np.linalg.norm(error))*1000,1),
                                    command_error_mm=round(float(np.linalg.norm(commanded_error))*1000,1),
                                    near_limits=[policy.model.joint(int(arm_ids[j])).name for j in np.flatnonzero(margins<.035)]))
            return command

        policy.update = observe
        return policy

    onboard_replay.sensor_policy = instrument
    try:
        receipt = onboard_replay.replay(folder)
    finally:
        onboard_replay.sensor_policy = factory
    # After 3.65 s the planner allows lowering if the base and the measured wrist
    # have both advanced far enough. The arm contributes the full 45 mm by then.
    settled = [r for r in samples if r['age'] > 3.65]
    base = [r for r in settled if np.clip(r['base_x']+.27, 0,.29)+.045 > .267]
    wrist = [r for r in settled if r['wrist_error_mm'] < 42]
    return dict(run=folder.name, replay=receipt, sample_count=len(settled),
                base_checks_passing=len(base), wrist_checks_passing=len(wrist),
                wrist_error_median_mm=round(float(np.median([r['wrist_error_mm'] for r in settled])),1) if settled else None,
                command_error_median_mm=round(float(np.median([r['command_error_mm'] for r in settled])),1) if settled else None,
                both_checks_passing=sum(r['wrist_error_mm'] < 42 for r in base),
                sample_series=samples[::25], last_sample=samples[-1] if samples else None)


if __name__ == '__main__':
    folder, output = map(Path,sys.argv[1:])
    result = trace_run(folder)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(result['run'],result['sample_count'],result['base_checks_passing'],result['wrist_checks_passing'],result['wrist_error_median_mm'])
