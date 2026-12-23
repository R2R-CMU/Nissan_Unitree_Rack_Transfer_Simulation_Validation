"""Clearance table along the S25 step A path, every 0.1 s (UNREVIEWED; offline; read-only).
Columns: phase, pull, wrist/forearm/palm to rack (mm), fingers to rack (mm), fingers to part (mm, closed rows show contact),
arm to torso (mm), body (non-arm robot geoms) to rack (mm, capped at 50 mm), part pose change from pull (mm).
Usage: PATH.npz PATH_PHASES.json OUT.json"""
import sys, os, json, importlib.util
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
PATH, PH, OUT = [os.path.realpath(a) for a in sys.argv[1:4]]
if os.path.commonpath([OUT, os.path.realpath(os.environ['TRIM_ROOT'])]) == os.path.realpath(os.environ['TRIM_ROOT']):
    raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT]
spec = importlib.util.spec_from_file_location('G', os.path.join(HERE, 'part3_regrip_closing.py'))
G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
sys.argv = _saved
P = G.P; M, D = P.M, P.D
z = np.load(PATH, allow_pickle=True); T = np.asarray(z['t']); Q = np.asarray(z['q']); NAMES = [str(n) for n in z['joint_names']]
ph = json.load(open(PH))
ends = [(p['phase'], p['end_t']) for p in ph['phases']]
def phase_of(t):
    for name, e in ends:
        if t <= e + 1e-9: return name
    return ends[-1][0]
WRIST = lambda b: b.startswith(('right_wrist', 'right_elbow', 'right_forearm', 'right_hand_palm')) or 'palm' in b
WG = [g for g in range(M.ngeom) if WRIST(P.body_name(g)) and M.geom_contype[g] != 0]
FG = [g for g in range(M.ngeom) if P.body_name(g).startswith('right_hand_') and not WRIST(P.body_name(g)) and M.geom_contype[g] != 0]
PG = [g for g in range(M.ngeom) if P.body_name(g) == 'part_S25' and M.geom_contype[g] != 0]
RACK = [g for g in range(M.ngeom) if P.is_rack(P.body_name(g)) and M.geom_contype[g] != 0]
ARMG = [g for g in range(M.ngeom) if P.body_name(g).startswith(('right_shoulder', 'right_elbow', 'right_forearm', 'right_wrist')) and M.geom_contype[g] != 0]
TORSO = [g for g in range(M.ngeom) if P.body_name(g).startswith(('torso', 'pelvis', 'waist')) and M.geom_contype[g] != 0]
BODY = [g for g in range(M.ngeom) if P.body_name(g).startswith(P.ROBOT_PREFIX) and M.geom_contype[g] != 0 and not WRIST(P.body_name(g)) and not P.body_name(g).startswith('right_') and not ('ankle' in P.body_name(g) or 'foot' in P.body_name(g))]
def md(a, b, dmax=0.05):
    ft = np.zeros(6); best = dmax
    for i in a:
        for j in b: best = min(best, mj.mj_geomDistance(M, D, i, j, dmax, ft))
    return round(float(best) * 1e3, 2)
sys.path.insert(0, HERE)
import stepa_common
ST = stepa_common.load_state()                 # the settled state is the only start state (refuses without STEPA_STATE)
QRUN0 = ST['qpos'].copy()
_pa = M.jnt_qposadr[M.body('part_S25').jntadr[0]]
PART_POS0 = QRUN0[_pa:_pa + 3].copy(); PART_QUAT0 = QRUN0[_pa + 3:_pa + 7].copy()
rows = []
for k in range(0, len(T), 10):
    t = float(T[k]); qv = Q[k]
    name = phase_of(t)
    # pull of the part from the phase: pull phase runs 0 -> 0.17 linearly over 2 to 6 s
    PE = float(os.environ['STEPA_PULL'])          # required (no default)
    if t <= 2.0: pull = 0.0
    elif t <= 6.0: pull = PE * (t - 2.0) / 4.0
    else: pull = PE
    D.qpos[:] = QRUN0                       # robot state first (base, posture) from the settled state
    for n, v in zip(NAMES, qv): D.qpos[P.JQ[n]] = v
    D.qpos[_pa:_pa + 3] = PART_POS0 + [-pull, 0, 0]; D.qpos[_pa + 3:_pa + 7] = PART_QUAT0   # part last, from the settled pose
    mj.mj_forward(M, D)
    mg = min(min(D.qpos[P.JQ[n]] - P.LO[n], P.HI[n] - D.qpos[P.JQ[n]]) for n in [P.WAIST] + P.ARM)
    rows.append(dict(t=round(t, 2), phase=name, pull=round(pull, 4), wrist_rack_mm=md(WG, RACK), finger_rack_mm=md(FG, RACK),
                     finger_part_mm=md(FG, PG), arm_torso_mm=md(ARMG, TORSO), body_rack_mm=md(BODY, RACK), margin_min=round(float(mg), 4)))
json.dump(rows, open(OUT, 'w'), indent=1)
def mn(k): return min(r[k] for r in rows)
print('rows', len(rows), 'min wrist-rack', mn('wrist_rack_mm'), 'min finger-rack', mn('finger_rack_mm'), 'min arm-torso', mn('arm_torso_mm'), 'min body-rack', mn('body_rack_mm'), 'min margin', mn('margin_min'), flush=True)
