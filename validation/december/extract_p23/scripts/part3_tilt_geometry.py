"""Tilt feasibility of the pillar cover about the rack mouth's bottom front edge (geometry only; UNREVIEWED; no simulation).
The part is rotated about a y-axis pivot at the mouth plane x = 0 and at its bottom face; for each angle the part is placed
rigidly and mujoco collision is queried for contacts between the part and anything other than the robot.
Two senses: 'rear sinks' (part end inside the rack goes down) and 'nose down' (outside end goes down).
Output: first blocking angle per sense (contact with rack geoms or floor), and minimum clearance to the floor at each angle.
Usage: part3_tilt_geometry.py PULL OUT_JSON     (env as part3_regrip_stance)"""
import sys, os, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
PULL = float(sys.argv[1]); OUT = os.path.abspath(sys.argv[2])
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
sys.path.insert(0, HERE)
import part3_regrip_stance as P
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

P.set_part(PULL); mj.mj_forward(P.M, P.D)
adr = int(P.M.jnt_qposadr[P.M.joint([n for n in [P.M.joint(i).name for i in range(P.M.njnt)] if 'part_S25' in n][0]).id])   # S25 free-joint address
pos0 = P.D.qpos[adr:adr+3].copy(); quat0 = P.D.qpos[adr+3:adr+7].copy()           # wxyz
bottom_z = P.D.xpos[P.PART_BODY][2] - 0.0355                                        # half thickness 0.071/2
pivot = np.array([0.0, P.D.xpos[P.PART_BODY][1], bottom_z])

def pose(theta_deg):
    Rr = Rot.from_rotvec([0, np.radians(theta_deg), 0])                              # about +y
    R0 = Rot.from_quat([quat0[1], quat0[2], quat0[3], quat0[0]])
    newpos = pivot + Rr.apply(pos0 - pivot)
    newq = (Rr * R0).as_quat()                                                       # xyzw
    return newpos, np.array([newq[3], newq[0], newq[1], newq[2]])

def contacts_at(theta):
    p, q = pose(theta)
    P.D.qpos[adr:adr+3] = p; P.D.qpos[adr+3:adr+7] = q
    P.mj.mj_kinematics(P.M, P.D); mj.mj_collision(P.M, P.D)
    out = []
    for k in range(P.D.ncon):
        c = P.D.contact[k]
        b1 = P.body_name(c.geom1); b2 = P.body_name(c.geom2)
        if 'part_S25' not in (b1, b2): continue
        other = b2 if b1 == 'part_S25' else b1
        out.append(dict(other=other, geom=(P.M.geom(c.geom2).name if b1 == 'part_S25' else P.M.geom(c.geom1).name), dist_mm=round(float(c.dist) * 1e3, 2)))
    return out

res = {}
for sense, sgn in (('rear_sinks', +1), ('nose_down', -1)):
    first = None; rows = []
    rows0 = contacts_at(0.0)   # contacts at 0 deg are the support (rest), not a block
    for th in np.arange(0, 61, 2.0):
        cs = contacts_at(sgn * th)
        rows.append(dict(theta=float(sgn * th), n_contacts=len(cs), geoms=sorted({c['geom'] for c in cs}), min_dist_mm=min([c['dist_mm'] for c in cs], default=None)))
        support = {c['geom'] for c in rows0}
        if first is None and th > 0 and any(c['geom'] not in support for c in cs):
            first = dict(theta=float(sgn * th), contacts=[c for c in cs if c['geom'] not in support][:6])
    res[sense] = dict(first_contact=first, rows=rows)
    print(sense, 'support at 0 deg geoms', sorted({c['geom'] for c in rows0}), 'first blocking angle', first['theta'] if first else 'none within 60 deg', 'geoms', (sorted({c['geom'] for c in first['contacts']}) if first else None), flush=True)
P.D.qpos[adr:adr+3] = pos0; P.D.qpos[adr+3:adr+7] = quat0
json.dump(dict(pull=PULL, pivot=pivot.tolist(), results=res), open(OUT, 'w'), indent=1)
print('wrote', OUT)
