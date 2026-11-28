"""Reconstruct guide contacts and hand clearance from saved whole-robot poses."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack.blender_model import recorded_model


def measure(folder):
    model = recorded_model(folder / 'scene.xml')
    data = mujoco.MjData(model)
    guide_ids = [i for i in range(model.ngeom) if '_dunnage_web_' in model.geom(i).name]
    hands = [i for i in range(model.ngeom) if model.geom_contype[i] and any(
        segment in model.body(model.geom_bodyid[i]).name for segment in ('hand', 'wrist', 'elbow'))]
    table = []
    with np.load(folder / 'trajectory.npz') as log:
        for order, route in enumerate(json.loads((folder/'summary.json').read_text())['orders']):
            indexes = np.flatnonzero(log['order_index'] == order)
            if not len(indexes):
                continue
            unit = model.body(route['unit']).id
            workpiece = np.flatnonzero((model.geom_bodyid == unit) & (model.geom_contype != 0))
            window = set(('preinsert','insert','lower','open','withdraw','finished','dropped'))
            gap = 1.0
            hand_pose = None
            stock_gap, stock_pose = 1.0, None
            previous = None
            transitions = []
            for k in indexes:
                phase = str(log['phase'][k])
                if phase not in window:
                    continue
                data.qpos[:] = log['qpos'][k]
                mujoco.mj_fwdPosition(model, data)
                t = round(float(log['time'][k]), 3)
                current = set()
                for contact in data.contact[:data.ncon]:
                    a,b = map(int,contact.geom)
                    if b in guide_ids:
                        a,b = b,a
                    if a in guide_ids and b in workpiece:
                        current.add(model.geom(a).name)
                if current != previous:
                    transitions.append({'t':t, 'phase':phase, 'guide_contacts':sorted(current)})
                    previous = current
                for guide in guide_ids:
                    for geom in workpiece:
                        if np.linalg.norm(data.geom_xpos[guide]-data.geom_xpos[geom]) > .24:
                            continue
                        distance = mujoco.mj_geomDistance(model,data,guide,int(geom),.18,None)
                        if distance < stock_gap:
                            stock_gap = distance
                            stock_pose = {'t':t,'phase':phase,'geom':model.geom(int(geom)).name,'guide':model.geom(guide).name}
                    for hand in hands:
                        if np.linalg.norm(data.geom_xpos[guide]-data.geom_xpos[hand]) > .24:
                            continue
                        distance = mujoco.mj_geomDistance(model,data,guide,hand,.18,None)
                        if distance < gap:
                            gap = distance
                            hand_pose = {'t':t, 'phase':phase,'guide':model.geom(guide).name,
                                         'hand_body':model.body(model.geom_bodyid[hand]).name}
            table.append({'part':route['unit'], 'transition_log':transitions,
                          'minimum_hand_gap_mm':round(gap*1000,2) if hand_pose else None,
                          'nearest_hand':hand_pose,'workpiece_gap_mm':round(stock_gap*1000,2) if stock_pose else None,
                          'nearest_workpiece':stock_pose})
    return {'method':'Native MuJoCo collision queries from saved 50 Hz MuJoCo Warp poses. No forces inferred. Minimum distance between guide pieces and both hands, wrists and elbows during insertion, release and withdrawal.', 'orders':table}


if __name__ == '__main__':
    ap=argparse.ArgumentParser();ap.add_argument('folder',type=Path);args=ap.parse_args()
    report=measure(args.folder)
    (args.folder/'guide-contact-check.json').write_text(json.dumps(report,indent=2)+'\n')
