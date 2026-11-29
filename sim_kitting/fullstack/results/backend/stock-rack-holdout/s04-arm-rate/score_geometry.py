"""Survey the resulting physical grasp and receiver contacts entirely after the run."""
import argparse
import json
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point


def score(directory):
    m = mujoco.MjModel.from_xml_path(str(directory/'scene.xml'))
    d = mujoco.MjData(m)
    tr = np.load(directory/'trajectory.npz')
    body = m.body('part_04').id
    goal, rotation = target_point(m, body, 4, 'back_door_finisher')
    floor_id = m.geom('floor').id
    best = None
    first_rack = None
    last = None
    taps = 0
    for i, t in enumerate(tr['time']):
        d.qpos[:] = tr['qpos'][i]
        mujoco.mj_forward(m,d)
        delta = d.xpos[body] - goal
        phi = np.clip((np.trace(rotation.T @ d.xmat[body].reshape(3,3))-1)/2,-1,1)
        pairs = d.contact.geom[:d.ncon]
        hits = m.geom_bodyid[pairs]==body
        valid = hits.any(axis=1) & (d.contact.dist[:d.ncon] <= .0005)
        other = np.where(hits[valid,0],pairs[valid,1],pairs[valid,0])
        names = [m.geom(int(g)).name or '' for g in other]
        rack = [n for n in names if 'target' in n or 'pocket' in n or 'receiver' in n]
        links = {m.body(int(m.geom_bodyid[g])).name for g in other}
        digits = sorted({n.split('_')[2] for n in links if n.startswith('right_hand_')})
        row = dict(time_s=round(float(t),3), phase=str(tr['phase'][i]),
                   distance_mm=round(float(np.linalg.norm(delta)*1000),1),
                   part_minus_goal_xyz_mm=(delta*1000).round(1).tolist(),
                   orientation_error_deg=round(float(np.rad2deg(np.arccos(phi))),2),
                   digit_contacts=digits, receiver_contact=rack, floor=bool(floor_id in other))
        if rack:
            taps += 1
            if first_rack is None:
                first_rack = row
        if best is None or row['distance_mm'] < best['distance_mm']:
            best = row
        last = row
    return dict(closest=best, first_receiver_contact=first_rack,
                receiver_contact_samples=taps, last=last, frames=len(tr['time']))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);parser.add_argument('output',type=Path)
    args=parser.parse_args()
    args.output.write_text(json.dumps(score(args.directory),indent=2)+'\n')
