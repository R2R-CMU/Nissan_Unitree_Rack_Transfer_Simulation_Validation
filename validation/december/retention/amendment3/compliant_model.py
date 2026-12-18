"""Task 2 model (advisor formulation). Unknowns: pad forces f_c (hand frame, on part), joint deflection
dq (joints of digits in contact, beyond the kinematic touch posture), part twist xi (6).
  joints:  sum_c J_c^T f_c + kp*dq = kp*e,      e = close - q_touch (predicted overtravel)
  stick:   J_c dq - t + [p_c]x w = 0            (pads move with the part at contact)
  part:    sum_c f_c = -W_h,  sum_c (p_c - com) x f_c = 0   (W_h = gravity in hand frame; 0 at closure)
q_touch_j = open_j + a_d (r_j - open_j), r_j from inverting soften() (a_d = closure_fraction).
Stage B (calibration, geometry only): replace kp*e by measured torques, dq by measured stall offsets."""
import sys, json, os
from pathlib import Path
import numpy as np, mujoco as mj
WT = Path(os.environ.get('WT', '/home/r2r/nissan-dec-wt-retention'))
sys.path.insert(0, str(WT))
from trimstack import motion
arm = motion._Arm(Path(os.environ['TRIM_ROOT']))
m, d = arm.m, arm.d
hand = arm.hand
DIGIT_BODY = {'thumb': 'right_hand_thumb_2_link', 'index': 'right_hand_index_1_link', 'middle': 'right_hand_middle_1_link'}
DIGIT_JOINTS = {g: [n for n in arm.fingers if g in n] for g in ['thumb', 'index', 'middle']}
MASS = 0.135; GVEC = np.array([0, 0, -9.81])

def inv_closure(open_v, close_v, a, inc):
    """Invert soften(): close = open + sign*min(|D|, max(0,a-.12)|D| + inc). Returns r (sample closed)."""
    x = close_v - open_v; s = np.sign(x); ax = abs(x)
    k = max(0.0, a - 0.12)
    if k > 0:
        D1 = (ax - inc)/k
        if D1 > 0 and abs(min(D1, k*D1 + inc) - ax) < 1e-9:
            return open_v + s*D1
    return open_v + s*ax   # clipped: close equals the sampled closed posture

def touch_and_overtravel(c):
    """Per-joint touch posture and predicted overtravel (close - q_touch) for a candidate."""
    inc = float(c['closure_allowance_rad'])
    a_of = {ct['digit']: float(ct['closure_fraction']) for ct in c['contacts']}
    qt, e, kp, lim = {}, {}, {}, {}
    for dg, a in a_of.items():
        for jn in DIGIT_JOINTS[dg]:
            o, cl = c['open'][jn], c['close'][jn]
            r = inv_closure(o, cl, a, inc)
            qt[jn] = o + a*(r - o)
            e[jn] = cl - qt[jn]
            ai = [i for i in range(len(arm.motor)) if m.joint(arm.motor[i]).name == jn][0]
            kp[jn] = float(arm.kp[ai]); lim[jn] = float(arm.limit[ai])
    return a_of, qt, e, kp, lim

def pad_points(c):
    T = np.asarray(c['T_part_hand'], float); Ti = np.linalg.inv(T)
    out = []
    for ct in c['contacts']:
        p = Ti[:3,:3] @ np.asarray(ct['point_part_m']) + Ti[:3,3]
        n = Ti[:3,:3] @ np.asarray(ct['normal_part']); n /= np.linalg.norm(n)
        out.append(dict(digit=ct['digit'], p=p, n=n))
    return out

def set_fingers(q_by_joint):
    for jn, v in q_by_joint.items():
        d.qpos[m.jnt_qposadr[m.joint(jn).id]] = v
    mj.mj_forward(m, d)

def jac_hand_cols(p_h, digit, joints):
    """3 x len(joints) translational Jacobian of the pad point (hand frame) for given finger joints."""
    R = d.xmat[hand].reshape(3,3); pw = d.xpos[hand] + R @ p_h
    jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, pw, m.body(DIGIT_BODY[digit]).id)
    Jh = R.T @ jp
    return np.stack([Jh[:, m.jnt_dofadr[m.joint(j).id]] for j in joints], axis=1)

def solve(c, mode='predicted', meas=None, gravity=False, com_h=None, wrist_R=None):
    pts = pad_points(c)
    a_of, qt, e, kp, lim = touch_and_overtravel(c)
    digits = [p['digit'] for p in pts]
    joints = [jn for dg in ['thumb','index','middle'] if dg in digits for jn in DIGIT_JOINTS[dg]]
    set_fingers({**qt})                      # Jacobians at the touch posture
    N = len(pts); nJ = len(joints)
    J = [jac_hand_cols(p['p'], p['digit'], DIGIT_JOINTS[p['digit']]) for p in pts]
    # build the full joint-column Jacobian of each pad over the active joints
    Jfull = []
    for k, p in enumerate(pts):
        cols = np.zeros((3, nJ))
        for jj, jn in enumerate(DIGIT_JOINTS[p['digit']]):
            cols[:, joints.index(jn)] = J[k][:, DIGIT_JOINTS[p['digit']].index(jn)]
        Jfull.append(cols)
    nx = 3*N + nJ + 6
    A = np.zeros((nx, nx)); b = np.zeros(nx)
    r = 0
    for jj, jn in enumerate(joints):          # joint rows
        for k, p in enumerate(pts):
            A[r, 3*k:3*k+3] = Jfull[k][:, jj]
        A[r, 3*N + jj] = kp[jn]
        if mode == 'predicted':
            b[r] = kp[jn]*e[jn]
        else:
            b[r] = meas['tau'][jn]
        r += 1
    for k, p in enumerate(pts):               # stick rows
        Pm = np.array([[0,-p['p'][2],p['p'][1]],[p['p'][2],0,-p['p'][0]],[-p['p'][1],p['p'][0],0]])
        A[r:r+3, 3*N:3*N+nJ] = Jfull[k]
        A[r:r+3, 3*N+nJ:3*N+nJ+3] = -np.eye(3)
        A[r:r+3, 3*N+nJ+3:3*N+nJ+6] = Pm
        r += 3
    com = np.zeros(3) if com_h is None else com_h
    W = -MASS*(wrist_R.T @ GVEC) if gravity else np.zeros(3)   # force balance target on the part
    for k, p in enumerate(pts):              # part force rows
        A[r:r+3, 3*k:3*k+3] = np.eye(3)
    b[r:r+3] = W; r += 3
    for k, p in enumerate(pts):              # part moment rows about com
        rr = p['p'] - com
        Sk = np.array([[0,-rr[2],rr[1]],[rr[2],0,-rr[0]],[-rr[1],rr[0],0]])
        A[r:r+3, 3*k:3*k+3] = Sk
    r += 3
    rank = int(np.linalg.matrix_rank(A, tol=1e-9))
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = float(np.linalg.norm(A @ x - b))
    pads = []
    for k, p in enumerate(pts):
        f = x[3*k:3*k+3]
        Fn = float(f @ p['n']); t = f - Fn*p['n']
        pads.append(dict(digit=p['digit'], Fn=Fn, Ft=float(np.linalg.norm(t)), ratio=float(np.linalg.norm(t)/max(abs(Fn),1e-9)), f=f.tolist()))
    dq = {jn: float(x[3*N+jj]) for jj, jn in enumerate(joints)}
    return dict(n_unknown=nx, rank=rank, nullity=nx-rank, resid=res, dq=dq, tau_pred={jn: float(kp[jn]*(e[jn]-dq[jn])) for jn in joints},
                overtravel=e, touch=qt, pads=pads, xi=x[3*N+nJ:].tolist(), mean_ratio=float(np.mean([p['ratio'] for p in pads])),
                sum_Ft=float(sum(p['Ft'] for p in pads)))

if __name__ == '__main__':
    L = json.loads(Path('/home/r2r/nissan-dec-runs/libraries/part1.json').read_text())
    out = {}
    for c in L['candidates']:
        try:
            res = solve(c, mode='predicted', gravity=False, wrist_R=np.eye(3))
            out[c['id']] = res
            print(c['id'], 'rank', res['rank'], '/', res['n_unknown'], 'resid', round(res['resid'],6),
                  'mean_ratio', round(res['mean_ratio'],3), 'sum_Ft', round(res['sum_Ft'],3),
                  [(p['digit'], round(p['Fn'],3), round(p['ratio'],3)) for p in res['pads']])
        except Exception as ex:
            out[c['id']] = dict(error=str(ex)); print(c['id'], 'ERROR', ex)
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
