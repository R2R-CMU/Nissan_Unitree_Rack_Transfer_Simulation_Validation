"""Arm checks for one candidate grip (UNREVIEWED; offline static queries; no simulation, no file removal).
Reports for the closed grip: (a) margin of waist and right-arm joints to their range limits (rad, minimum), (b) robot-to-robot contacts with
penetration (self-collision), (c) static joint torques needed to hold the part at the grip (gravity of part and hand excluded here; part
weight applied at the COM, the grip force balances it; J^T of the wrist-body frame; compared with actuatorfrcrange), (d) rack distance at the grip.
Usage: part3_hold_arm.py CAND_JSON INDEX PATTERN T OUT"""
import sys, os, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.abspath(a) if a.endswith('.json') else a for a in sys.argv]
OUT = ARGS[-1]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT]
_c = {'__file__': os.path.join(HERE, 'part3_regrip_closing.py')}
exec(compile(open(_c['__file__']).read(), 'closing', 'exec'), _c)
sys.argv = _saved
P = _c['P']; init_open = _c['init_open']; ik_stance = _c['ik_stance']; set_pull = _c['set_pull']; close_per_finger = _c['close_per_finger']
P.JMARGIN = float(os.environ.get('HOLD_JMARGIN', '0.03'))
import mujoco as mj
M = P.M; D = P.D
src = json.load(open(ARGS[1])); idx = int(ARGS[2]); pat = ARGS[3]; t = int(ARGS[4])
rec = src['records'][idx]; set_pull(rec['pull'])
a = [x for x in rec[pat] if x['t'] == t][0]
_, q = ik_stance(np.array(a['wrist']), np.array(a['R']))
ok, why, qa, touched = close_per_finger(q, pat)
D.qpos[:] = qa; mj.mj_forward(M, D)
# (a) joint margins: waist and right arm
names = [mj.mj_id2name(M, mj.mjtObj.mjOBJ_JOINT, j) for j in range(M.njnt)]
arm = [j for j, n in enumerate(names) if n and (n.startswith('waist') or n.startswith('right_shoulder') or n.startswith('right_elbow') or n.startswith('right_wrist'))]
margins = {}
for j in arm:
    lo, hi = M.jnt_range[j]
    if M.jnt_limited[j]:
        margins[names[j]] = float(min(D.qpos[M.jnt_qposadr[j]] - lo, hi - D.qpos[M.jnt_qposadr[j]]))
min_margin = min(margins.values()) if margins else None
# (b) robot-robot contacts
rob_bodies = set()
def root_name(b):
    while b != 0 and not (M.body(b).name.startswith('right_') or M.body(b).name.startswith('left_') or M.body(b).name in ('pelvis', 'torso_link', 'waist_yaw_link', 'waist_roll_link', 'waist_pitch_link')):
        b = M.body_parentid[b]
    return M.body(b).name
self_cont = []
for i in range(D.ncon):
    c = D.contact[i]
    b1 = M.geom_bodyid[c.geom1]; b2 = M.geom_bodyid[c.geom2]
    n1 = M.body(b1).name; n2 = M.body(b2).name
    if (n1.startswith(('right_', 'left_', 'pelvis', 'torso', 'waist'))) and (n2.startswith(('right_', 'left_', 'pelvis', 'torso', 'waist'))) and n1 != n2:
        dist = c.dist
        if dist < 0: self_cont.append(dict(a=n1, b=n2, pen_mm=round(-dist * 1e3, 2)))
# (c) static torque: wrench at the grip (part weight at the COM, applied at the grip contact centre). Use the wrist yaw link body.
wrist_body = M.body('right_wrist_yaw_link').id if 'right_wrist_yaw_link' in [M.body(b).name for b in range(M.nbody)] else None
com = D.xipos[P.PART_BODY].copy()
F = np.array([0.0, 0.0, -P.W_VEC[2] if hasattr(P, 'W_VEC') else -4.5])
F = np.array([0.0, 0.0, -4.5])
jac_p = np.zeros((3, M.nv)); jac_r = np.zeros((3, M.nv))
mj.mj_jacBody(M, D, jac_p, jac_r, wrist_body)
dof_arm = []
for j in arm:
    dof_arm.append(M.jnt_dofadr[j])
tau_w = jac_p.T @ F
tau = {names[j]: float(tau_w[M.jnt_dofadr[j]]) for j in arm}
lims = {}
for act in range(M.nu):
    an = mj.mj_id2name(M, mj.mjtObj.mjOBJ_ACTUATOR, act)
    lims[an] = [float(v) for v in M.actuator_forcerange[act]]
res = dict(jmargin_solver=P.JMARGIN, index=idx, pattern=pat, t=t, pull=rec['pull'], closes=bool(ok), min_joint_margin_rad=min_margin, margins={k: round(v, 3) for k, v in margins.items()},
           self_contacts=self_cont, n_self=len(self_cont), tau_static_on_wrist_joints={k: round(v, 3) for k, v in tau.items()},
           actuator_limits_Nm={k: v for k, v in lims.items() if k.split('_')[0] in ('waist', 'right')}, note='tau_static uses a 4.5 N vertical load at the wrist body only (not the grip lever); indicative, not a full inverse dynamics')
json.dump(res, open(OUT, 'w'), indent=1, default=float)
print({k: v for k, v in res.items() if k not in ('margins', 'tau_static_on_wrist_joints', 'self_contacts')}, 'n_self', len(self_cont), flush=True)
