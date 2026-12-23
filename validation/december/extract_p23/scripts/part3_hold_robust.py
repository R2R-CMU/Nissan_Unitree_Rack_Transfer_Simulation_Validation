"""Robustness of one candidate hand to placement error, with the load-carrying-digit rule (UNREVIEWED; offline static queries; no simulation,
no file removal). Overlap limit 2.6 mm.

Rule ("hand closes", coordinator 2026-12-24): every digit that carries load (is in contact at its stop) must move at least 0.5 mm
under its closing torque, measured as the displacement of a material point (the first contact point, in the body frame) of that digit,
while the overlap stays <= 2.6 mm. Digits without load are not tested. Closure itself = closing per finger (closing module) with every
digit of the pattern touching; the lambda factor is the coupled-cone outer bound with clearance (closing module).

Modes:
  robust  CAND_JSON INDEX PATTERN METHOD N SEED OUT   placement variations (+-3 mm per axis, +-3 deg per axis) around the candidate wrist
          METHOD = fing | common (the method under which the candidate was found)
  nominal CAND_JSON INDEX PATTERN METHOD OUT           the candidate itself (t of the record is used as stored)
Input candidates: the sample JSON from the closing script (records with per-attempt wrist and R)."""
import sys, os, json, hashlib
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.abspath(a) if a.endswith('.json') else a for a in sys.argv]
MODE = ARGS[1]
OUT = ARGS[-1]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
# load helpers from the closing module without running its modes
_saved = sys.argv
sys.argv = ['x', 'none', OUT]
_c = {'__file__': os.path.join(HERE, 'part3_regrip_closing.py')}
exec(compile(open(_c['__file__']).read(), 'closing', 'exec'), _c)
sys.argv = _saved
P = _c['P']; close_per_finger = _c['close_per_finger']; clearance_and_lambda = _c['clearance_and_lambda']
init_open = _c['init_open']; set_group = _c['set_group']; part_contacts = _c['part_contacts']
ik_stance = _c['ik_stance']; set_pull = _c['set_pull']; common_closure = _c['common_closure']
FB = _c['FB']; PATTERNS = {'TI': ('thumb', 'index'), 'TIM': ('thumb', 'index', 'middle')}
PEN = 0.0026; TRAVEL_MIN = 0.0005
P.JMARGIN = float(os.environ.get('HOLD_JMARGIN', '0.03'))   # solver joint margin (module global in the stance module)

def body_id(name): return P.mj.mj_name2id(P.M, P.mj.mjtObj.mjOBJ_BODY, name)

def world_pt(bid, loc):
    return P.D.xpos[bid] + P.D.xmat[bid].reshape(3, 3) @ loc

def group_contacts(cons, g_bodies):
    return [c for c in cons if c['robot_body'] in g_bodies]

def load_rule(q_stop, pat, method, touched, ds=0.005, kmax=400):
    """Returns (travel_mm per digit, max overlap m). Each load-carrying digit closes ALONE from its stop in ds steps (common: all digits
    together from the common fraction). Its material point (first contact of that digit, body frame) must move >= 0.5 mm while the overlap
    stays <= 2.6 mm. Digits not in contact at the stop are reported as not carrying load (travel None)."""
    P.D.qpos[:] = q_stop; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    cons0 = [c for c in part_contacts(q_stop) if c['robot_body'] in FB]
    groups = list(PATTERNS[pat])
    bodies_of = {'thumb': ['right_hand_thumb_0_link', 'right_hand_thumb_1_link', 'right_hand_thumb_2_link'],
                 'index': ['right_hand_index_0_link', 'right_hand_index_1_link'],
                 'middle': ['right_hand_middle_0_link', 'right_hand_middle_1_link']}
    travel = {}; maxpen = 0.0
    for g in groups:
        cs = [c for c in cons0 if c['robot_body'] in bodies_of[g]]
        if not cs: travel[g] = None; continue
        c = cs[0]; bid = body_id(c['robot_body'])
        P.D.qpos[:] = q_stop; P.mj.mj_kinematics(P.M, P.D)
        loc = P.D.xmat[bid].reshape(3, 3).T @ (np.array(c['pos']) - P.D.xpos[bid])
        start = world_pt(bid, loc)
        best = 0.0
        for k in range(1, kmax + 1):
            qq = q_stop.copy()
            if method == 'common':
                for n in P.FINGER: qq[P.JQ[n]] = P.OPEN.get(n, 0.0)
                for n, v in P.finger_target(pat, min(_f_common[0] + k * ds, 1.0)).items(): qq[P.JQ[n]] = v
            else:
                set_group(qq, pat, g, min(touched[g] + k * ds, 1.0))
            P.D.qpos[:] = qq; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
            cons_all = part_contacts(qq)
            pen = -min((cc['dist'] for cc in cons_all), default=0.0)
            if pen > PEN: break
            maxpen = max(maxpen, pen)
            best = max(best, float(np.linalg.norm(world_pt(bid, loc) - start)))
            if best >= TRAVEL_MIN: break
        travel[g] = best
    return travel, maxpen

_f_common = [0.0]

def evaluate(q_hand, pat, method):
    """Closure + clearance + lambda + load rule for one closed hand. Returns dict."""
    out = dict(ik=q_hand is not None)
    if q_hand is None: return out
    if method == 'common':
        ok, f, _, _ = P.closure(pat, q_hand, n_steps=100)
        out['closes'] = bool(ok)
        if not ok: return out
        _f_common[0] = float(f)
        qc = q_hand.copy()
        for n in P.FINGER: qc[P.JQ[n]] = P.OPEN.get(n, 0.0)
        for n, v in P.finger_target(pat, f).items(): qc[P.JQ[n]] = v
        q_stop = qc; touched = {g: float(f) for g in PATTERNS[pat]}
    else:
        ok, why, qa, touched = close_per_finger(q_hand, pat)
        out['closes'] = bool(ok)
        if not ok: out['why'] = why; return out
        q_stop = qa
    clear, lam, info = clearance_and_lambda(q_stop)
    out.update(clear=bool(clear), lam=lam, touched=touched)
    travel, maxpen = load_rule(q_stop, pat, method, touched)
    out.update(travel_mm={g: (None if v is None else round(v * 1e3, 3)) for g, v in travel.items()}, maxpen_mm=round(maxpen * 1e3, 3))
    out['load_rule'] = bool(all(v is None or v >= TRAVEL_MIN for v in travel.values()) and any(v is not None for v in travel.values()))
    out['pass'] = bool(out['closes'] and clear and out['load_rule'] and lam is not None and lam > 1.5)
    return out

def cand_from(json_path, idx, pat, t):
    src = json.load(open(json_path))
    rec = src['records'][idx]; set_pull(rec['pull'])
    a = [x for x in rec[pat] if x['t'] == t][0]
    return rec, a

if MODE == 'nominal':
    rec_idx = int(ARGS[3]); pat = ARGS[4]; method = ARGS[5]; t = int(ARGS[6])
    rec, a = cand_from(ARGS[2], rec_idx, pat, t)
    _, q = ik_stance(np.array(a['wrist']), np.array(a['R']))
    res = evaluate(q, pat, method)
    res.update(index=rec_idx, pattern=pat, method=method, t=t, pull=rec['pull'], site=rec['site'])
    json.dump(res, open(OUT, 'w'), indent=1, default=float)
    print({k: v for k, v in res.items() if k != 'touched'}, flush=True)
elif MODE == 'robust':
    rec_idx = int(ARGS[3]); pat = ARGS[4]; method = ARGS[5]; N = int(ARGS[6]); seed = int(ARGS[7]); t = int(ARGS[8]) if len(ARGS) > 9 else None
    rec, a = cand_from(ARGS[2], rec_idx, pat, t if t is not None else 0)
    W0 = np.array(a['wrist']); R0 = np.array(a['R'])
    rng = np.random.default_rng(seed)
    rows = []
    for i in range(N):
        dw = rng.uniform(-3, 3, 3) * 1e-3
        rv = np.radians(rng.uniform(-3, 3, 3))
        Rn = Rot.from_rotvec(rv).as_matrix() @ R0
        st, q = ik_stance(W0 + dw, Rn)
        r = evaluate(q, pat, method); r['i'] = i; r['dw_mm'] = (dw * 1e3).round(3).tolist(); r['drot_deg'] = np.degrees(rv).round(3).tolist()
        rows.append(r)
    n_ik = sum(1 for r in rows if r['ik'])
    n_cl = sum(1 for r in rows if r.get('closes'))
    n_pass = sum(1 for r in rows if r.get('pass'))
    summ = dict(N=N, seed=seed, pattern=pat, method=method, index=rec_idx, pull=rec['pull'], ik=n_ik, closes_pen26=n_cl, pass_all=n_pass,
                closes_and_clear=sum(1 for r in rows if r.get('closes') and r.get('clear')),
                load_rule=sum(1 for r in rows if r.get('closes') and r.get('load_rule')))
    json.dump(dict(summary=summ, rows=rows), open(OUT, 'w'), indent=1, default=float)
    print(summ, flush=True)

elif MODE == 'share':
    # usage: share CENTERS_JSON N SEED OUT ; centers = list of dict(label, wrist, R, pattern, method, pull). Each centre gets N
    # placement variations (+-3 mm per axis, +-3 deg per axis) and the share of successes (closure <= 2.6 mm, clear, load rule, lambda > 1.5).
    centers = json.load(open(ARGS[2])); N = int(ARGS[3]); seed = int(ARGS[4])
    res = []
    for ci, cc in enumerate(centers):
        set_pull(cc['pull'])
        W0 = np.array(cc['wrist']); R0 = np.array(cc['R']); pat = cc['pattern']; method = cc['method']
        rng = np.random.default_rng(seed + ci)
        n_ok = 0; lams = []; rows_ok = 0
        for i in range(N):
            dw = rng.uniform(-3, 3, 3) * 1e-3
            rv = np.radians(rng.uniform(-3, 3, 3))
            Rn = Rot.from_rotvec(rv).as_matrix() @ R0
            st, q = ik_stance(W0 + dw, Rn)
            r = evaluate(q, pat, method)
            if r.get('pass'): n_ok += 1
            if r.get('lam') is not None and r.get('closes'): lams.append(r['lam'])
        res.append(dict(label=cc['label'], pull=cc['pull'], pattern=pat, method=method, N=N, share=n_ok / N, n_pass=n_ok,
                        median_lam_closing=(float(np.median(lams)) if lams else None)))
        print(res[-1], flush=True)
    json.dump(dict(centers=res, HOLD_JMARGIN=P.JMARGIN, seed=seed), open(OUT, 'w'), indent=1, default=float)
