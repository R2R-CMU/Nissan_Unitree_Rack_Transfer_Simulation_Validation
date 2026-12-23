"""Bracket search: standoff, height, side and aim for one fixed bracket camera (direct measurement),
conservative clearance to the robot over the whole route, and direct e_part sigma on sampled rows.
Also crossed pairs. Pre-registered in PREREG.md (sections 2 and 6). Writes JSON to argv[1]."""
import json, sys, itertools
import numpy as np
import geom as G
import evaluate as E

ROBOT_PREFIX = ('pelvis', 'torso_link', 'waist_', 'left_', 'right_', 'head_', 'logo')
ROBOT_GEOMS = [g for g in range(G.M.ngeom) if G.M.body(G.M.geom_bodyid[g]).name.startswith(ROBOT_PREFIX)
               and (G.M.geom_contype[g] or G.M.geom_conaffinity[g])]
PART_GEOMS = [g for g in range(G.M.ngeom) if G.M.geom_bodyid[g] == G.PART_BODY and G.M.geom_dataid[g] >= 0]

def clearance_rows(cam_pos, rows):
    """Conservative clearance (m) from a camera point to robot and part geoms: |c - x| - bounding radius."""
    best = np.inf
    for r in rows:
        G.set_state(row=r)
        for g in ROBOT_GEOMS + PART_GEOMS:
            d = np.linalg.norm(cam_pos - G.D.geom_xpos[g]) - G.M.geom_rbound[g]
            best = min(best, d)
    return best

def e_part_sigma(C):
    cov, st, pts = E.direct(C)
    if cov is None:
        return None, 0
    s = G.rel_part_sigmas(E.to_centre(cov, G.part_centre()) + G.bias_cov())
    return s, 12

if __name__ == '__main__':
    rows = [50, 60, 70, 78]
    cands = []
    for x, y, z in itertools.product([-0.10, -0.20, -0.30], [-0.25, -0.60, -0.95], [1.20, 1.42, 1.55]):
        cands.append(dict(pos=[x, y, z], aim=[0.25, -0.60, 1.12]))
    out = []
    for cand in cands:
        pos = np.array(cand['pos'], float)
        clr = clearance_rows(pos, range(len(G.PATH)))
        C = G.camera_pose('bracket', pos, cand['aim'])
        G.set_state(row=78)
        sig = {}
        for r in rows:
            G.set_state(row=r)
            C = G.camera_pose('bracket', pos, cand['aim'])
            s, rank = e_part_sigma(C)
            sig[r] = None if s is None else dict(y=s['y'], x=s['x'], z=s['z'], e_part=s['e_part'], rz=s['rz'], rank=rank)
        out.append(dict(cand, clearance_m=float(clr), sig=sig))
        print(cand['pos'], 'clear', round(clr * 1e3, 1), 'mm', 'row78 y', None if sig[78] is None else round(sig[78]['y'] * 1e3, 2), flush=True)
    json.dump(out, open(sys.argv[1], 'w'), indent=0, default=float)
