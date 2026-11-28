"""Experimental D02 servo using the existing head image, hand encoders and rack survey."""
import numpy as np
import mujoco

from sim_kitting.fullstack.compact_cell import local
from loaded_reach import enable_loaded_reach


def enable_loaded_visual_servo(policy):
    enable_loaded_reach(policy)
    navigate_phase = policy._goto
    solve_arm = policy._ik
    feedback = {'seen': [], 'samples': [], 'last': -np.inf}

    def observe():
        p = policy
        if 'head' not in p.camera_frames or p.clock == feedback['last']:
            return
        feedback['last'] = p.clock
        pose = p._inspect_held()
        if pose is None:
            return
        position, angle = pose
        angle_error = np.degrees(np.arccos(np.clip((np.trace(p.place_rotation.T @
            p._world_to_rack_rotation @ angle) - 1) / 2, -1, 1)))
        # Update the hand target when the part shifts inside the fingers. Limit
        # each correction to keep optical jitter out of the joint demands.
        previous_position, previous_rotation = p.place.copy(), p.rot.copy()
        p._placement_from_observation(pose)
        delta = p.place - previous_position
        p.place = previous_position + delta * min(1., .012 / max(1e-9, np.linalg.norm(delta)))
        relative = previous_rotation.T @ p.rot
        q = np.empty(4)
        mujoco.mju_mat2Quat(q, relative.ravel())
        angular = np.empty(3)
        mujoco.mju_quat2Vel(angular, q, 1.)
        speed = float(np.linalg.norm(angular))
        if speed > .075:
            mujoco.mju_axisAngle2Quat(q, angular / speed, .075)
            limited = np.empty(9)
            mujoco.mju_quat2Mat(limited, q)
            p.rot = previous_rotation @ limited.reshape(3,3)
        residual = local('target', position) - p.dest
        sample = dict(t=float(p.clock), xyz_m=residual.tolist(), angle_deg=float(angle_error))
        feedback['samples'].append(sample)
        feedback['seen'] = (feedback['seen'] + [sample])[-2:]

    from sim_kitting.fullstack.physics import rz
    from sim_kitting.fullstack.compact_cell import YAW
    policy._world_to_rack_rotation = rz(-YAW['target'])

    def transition(phase):
        p = policy
        if (p.phase, phase) in {('insert','lower'),('lower','open')}:
            observe()
            seen = feedback['seen']
            recent = len(seen) == 2 and all(0 <= p.clock-s['t'] <= .46 for s in seen)
            max_height = .065 if phase == 'lower' else .030
            aligned = recent and all(np.linalg.norm(s['xyz_m'][:2]) <= .030 and
                -.012 <= s['xyz_m'][2] <= max_height and s['angle_deg'] <= 16 for s in seen)
            if not aligned or not p._bilateral():
                return
        return navigate_phase(phase)

    def arm(position, rotation, seed=None):
        if policy.phase in {'insert','lower'}:
            observe()
        return solve_arm(position, rotation, seed)

    policy._ik = arm
    policy._goto = transition
    return feedback
