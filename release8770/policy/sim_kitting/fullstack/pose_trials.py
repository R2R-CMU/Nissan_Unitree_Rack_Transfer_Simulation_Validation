"""Cross two G1 starts with two part orientations for each Nissan family on the GPU."""
import argparse
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from .compact_cell import cell

# Offsets in the surveyed source rack's axes. Each trio is x and y in metres, yaw in degrees.
ROBOT_STARTS = {"left": (-.035, -.045, 8.), "right": (.035, .045, -8.)}
PART_STARTS = {"cw": (.008, -.012, -12.), "ccw": (-.008, .012, 12.)}
SLOTS = {"pillar": 7, "hatch": 8, "door": 6}
SEED = 731109


def yaw_quat(degrees):
    half = np.radians(degrees) / 2.
    return [np.cos(half), 0., 0., np.sin(half)]


def set_start(job, robot, part):
    if job.cycles or job.data.time or len(job.orders) != 1:
        raise ValueError("Initial poses can only be set before the first physics step of a single order.")
    r_x,r_y,r_yaw = ROBOT_STARTS[robot]
    p_x,p_y,p_yaw = PART_STARTS[part]
    m,d = job.model,job.data
    d.qpos[:2] += [r_x,r_y]
    d.qpos[3:7] = yaw_quat(r_yaw)
    active = job.orders[0]
    joint = m.joint(active['unit']+'_free').qposadr.item()
    nominal = cell('source',active['source'])
    d.qpos[joint:joint+2] = nominal[:2] + [p_x,p_y]
    d.qpos[joint+3:joint+7] = yaw_quat(p_yaw)
    mujoco.mj_forward(m,d)
    # The controller keeps its nominal starting estimate. Only sensors can correct it.
    # The evaluator needs the actual start of the workpiece to measure lift and travel.
    job.initial = d.xpos[job.part_body].copy()
    job.spawn_poses[job.part_name] = job.initial.copy()
    contacts = [float(c.dist) for c in d.contact[:d.ncon] if any(int(g) in job.part_geoms for g in c.geom)]
    if contacts and min(contacts) < -.001:
        raise ValueError("Part already intersects another body at initialization.")
    return dict(robot_offset_xy_m=[r_x,r_y], robot_yaw_deg=r_yaw,
                part_offset_from_slot_xy_m=[p_x,p_y], part_yaw_deg=p_yaw,
                initial_robot_xyz_m=d.qpos[:3].tolist(), initial_part_xyz_m=job.initial.tolist(),
                initial_part_penetration_mm=round(1000*max(0.,-min(contacts, default=0.)),3),
                cell=active['source']+1, part_family=active['family'])


def main():
    from . import warp_batch
    from .compact_score import inspect_run
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('family',choices=SLOTS)
    parser.add_argument('robot',choices=ROBOT_STARTS)
    parser.add_argument('part',choices=PART_STARTS)
    parser.add_argument('--finger-clearance', action='store_true')
    args=parser.parse_args()
    if args.finger_clearance and args.family != 'pillar':
        parser.error('The open-hand adjustment applies to B-pillar transfers.')
    slot=SLOTS[args.family]
    folder=args.root/f'{args.family}-{args.robot}-{args.part}'
    hatch=args.family=='hatch'
    result=warp_batch.run(folder, count=1, seed=SEED, gait='sonic-aisle', device_torques=True,
                          layout='compact', physics_profile='sleep-250hz', arm_body_contact=True,
                          units_per_family=5, orders=[(slot,slot)], yield_to_station=True,
                          fixture_set='pilot' if hatch else 'order', nose_pocket=hatch,
                          seat_feedback=hatch, grasp_feedback=hatch, pillar_clearance=args.family=='pillar',
                          initial_condition=(args.robot,args.part), finger_clearance=args.finger_clearance)
    score=inspect_run(folder)
    print(json.dumps(dict(case=folder.name, accepted=score['accepted'], phase=result['final_phase'],
                          seconds=result['t'], hash=hashlib.sha256((folder/'trajectory.npz').read_bytes()).hexdigest())))


if __name__=='__main__':
    main()
