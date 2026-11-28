"""Experimental high B-pillar docking command, driven only by robot-side measurements."""
import numpy as np


def enable_upper_dock(policy):
    if policy.part_type != 'lh_upper_b_pillar' or policy.target_slot >= 5:
        raise ValueError('This dock was designed for upper B-pillar insertion')
    navigate = policy.nav.command
    solve = policy._ik
    waist = [policy.model.actuator('waist_'+axis+'_joint').id for axis in ('yaw','roll','pitch')]
    normal_lateral = policy.target_dock_lateral
    load_posture = np.deg2rad([18.,-7.,10.])
    phases = {'insert','lower','open'}
    def navigation(station, slot=0, goal_offset_x=0.):
        # Keep the calibrated occupancy map and original margin. Move the feet
        # through the existing gait so the right shoulder can approach the pocket.
        aligning = station=='target' and policy.phase in phases
        u = float(np.clip(policy.stage_age/2.,0.,1.)) if policy.phase=='insert' else 1.
        policy.target_dock_advance = .030*u if aligning else 0.
        lateral = normal_lateral-.040*u if aligning else normal_lateral
        if abs(lateral-policy.target_dock_lateral)>.0005:
            policy.nav.target_key = None
        policy.target_dock_lateral=lateral
        return navigate(station,slot,goal_offset_x)

    def arm(position, orientation, seed=None):
        target = load_posture if policy.phase in phases else np.zeros(3)
        policy.targetq[waist] += np.clip(target-policy.targetq[waist],-.0035,.0035)
        return solve(position,orientation,seed)

    policy.nav.command = navigation
    policy._ik = arm
