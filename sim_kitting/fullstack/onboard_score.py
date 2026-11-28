"""Post-run physical scoring. This module never provides observations to the robot."""
import math

import mujoco
import numpy as np

from .compact_cell import cell, world, YAW
from .compact_job import placement_rotation
from .physics import rz


def target_point(model, body, slot, family):
    """Project the known part envelope onto the bottom of the specified pocket."""
    rotation = placement_rotation(family)
    edges = []
    for g in np.flatnonzero((model.geom_bodyid == body) & (model.geom_contype != 0)):
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, model.geom_quat[g])
        R = rotation @ R.reshape(3, 3)
        radius = (model.geom_size[g, 0] if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
                  else abs(R[2]) @ model.geom_size[g])
        edges.append((rotation @ model.geom_pos[g])[2] - radius)
    p = cell('target', slot)
    p[2] -= min(edges)
    if family == 'upper_hatch_finisher':
        p[0] += .036
    return world('target', p), rz(YAW['target']) @ rotation


def score_trace(model, trace, orders, initial, terminal, physics, decisions=()):
    """Replay saved joint readings after stopping the policy. Count retained placements and slips."""
    d = mujoco.MjData(model)
    hand = np.array([model.body(b).name.startswith(('right_hand_', 'left_hand_'))
                     or model.body(b).name.endswith('wrist_yaw_link') for b in model.geom_bodyid])
    right = np.array([model.body(b).name.startswith('right_hand_') for b in model.geom_bodyid])
    floor = model.geom('floor').id
    contact_counts = physics['physical_contact_audit']['per_workpiece_samples']
    targets = []
    for order in orders:
        body = model.body(order['unit']).id
        prefix = f'target_cell{order["target"]+1:02d}'
        supports = np.array([model.geom(g).name.startswith((prefix+'_saddle', prefix+'_dunnage', prefix+'_shelf'))
                             for g in range(model.ngeom)])
        targets.append((body, supports, *target_point(model, body, order['target'], order['family'])))
    seen = set(trace['order_index'])
    last = {int(k): np.flatnonzero(trace['order_index']==k)[-1] for k in seen}
    first = {int(k): np.flatnonzero(trace['order_index']==k)[0] for k in seen}
    observed = {entry['index']: entry for entry in decisions}
    rows = []
    for k, (order, (body, supports, goal, desired)) in enumerate(zip(orders, targets)):
        row = dict(source=order['source']+1, destination=order['target']+1, family=order['family'],
                   attempted=k in seen, accepted=False, drop=False, operator_intervention=False,
                   cycle_seconds=None, stop='unattempted', initial_pose=initial['parts'][order['unit']])
        rows.append(row)
        if k not in seen:
            continue
        touched = False
        unsupported_z = None
        descent = 0.
        final_rest = False
        held_start_z = None
        lift = 0.
        trajectory = np.arange(first[k],last[k]+1)
        for i in np.unique(np.append(trajectory,len(trace['time'])-1)):
            d.qpos[:] = trace['qpos'][i]
            mujoco.mj_kinematics(model, d)
            mujoco.mj_comPos(model, d)
            mujoco.mj_collision(model, d)
            cs = d.contact
            pair = cs.geom[:d.ncon]
            side = model.geom_bodyid[pair] == body
            select = (side[:,0]|side[:,1]) & (cs.dist[:d.ncon]<=.0005)
            neighbors = np.where(side[select,0],pair[select,1],pair[select,0])
            z = d.xpos[body,2]
            if i <= last[k]:
                if right[neighbors].any():
                    touched=True
                    if held_start_z is None:
                        held_start_z=z
                if touched:
                    lift=max(lift,z-held_start_z)
                    if unsupported_z is not None:
                        descent=max(descent,unsupported_z-z)
                    unsupported_z=None if len(neighbors) else max(z,unsupported_z if unsupported_z is not None else z)
            if i == last[k] or i == len(trace['time'])-1:
                normals=cs.frame[:d.ncon,2][select]
                supported=bool(np.any(supports[neighbors] & (np.where(side[select,0],-normals,normals)>.17)))
                R=d.xmat[body].reshape(3,3)
                err=float(np.linalg.norm(d.xpos[body]-goal))
                deg=math.degrees(math.acos(np.clip((np.trace(desired.T@R)-1)/2,-1,1)))
                tilt=abs(math.degrees(math.asin(np.clip((rz(-YAW['target'])@R)[2,2],-1,1))))
                dof=model.joint(order['unit']+'_free').dofadr.item()
                linear=float(np.linalg.norm(trace['qvel'][i,dof:dof+3]))
                angular=float(np.linalg.norm(trace['qvel'][i,dof+3:dof+6]))
                seated=supported and not hand[neighbors].any() and err<.05 and deg<=20 and tilt<=15 and linear<.025 and angular<.15
                if i==last[k]:
                    final_rest=seated
                if i==len(trace['time'])-1:
                    row.update(position_error_mm=round(1000*err,2), angular_error_deg=round(deg,2),
                               rest_speed_m_s=round(linear,5), in_assigned_pocket=supported,
                               physically_released=not bool(hand[neighbors].any()))
                    final_rest=final_rest and seated
        drop=bool(contact_counts[order['unit']]['floor'] or descent>=.030)
        row['accepted']=bool(final_rest and touched and lift>.020 and not drop)
        row['drop']=drop
        decision=observed.get(k)
        row['robot_requested_help']=decision is not None and decision['measured_success'] is False
        row['operator_intervention']=row['robot_requested_help'] or not row['accepted']
        row['stop']=(decision['reason'] if row['robot_requested_help'] else
                     'placed' if row['accepted'] else
                     terminal if last[k]==len(trace['time'])-1 else 'placement_unverified')
        duration=decision['duration_s'] if decision is not None else trace['time'][last[k]]-trace['time'][first[k]]
        row['cycle_seconds']=round(float(duration),3)
        row['lift_m']=round(lift,4)
        row['unsupported_descent_m']=round(descent,4)
    return rows
