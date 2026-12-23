"""Per-finger closing versus common closing, same samples (UNREVIEWED REVISION 2; offline static contact/LP queries only;
no simulation, no build, no file deletion). Overlap limit PEN_MAX = 2.6 mm.

Each sample: a W, T or N pair (B, E, H dropped), a placement (roll, tilt) and a stance from IK at the placed wrist.
Attempts: t=0 at the placed wrist, then up to 6 pre-drawn wrist jitters (+-3 mm, +-3 deg, drawn whether or not IK succeeds).
For every attempt and every pattern (TI, TIM) both methods are evaluated on the same wrist:
  common : all digits move on one fraction f (part3_regrip_stance.closure, 100 steps)
  fing   : each digit closes alone in 0.01 steps and stops at its own first contact (torque-limit analogue)
A success needs closure AND clearance (wrist front >= 10 mm, rack >= 5 mm, no rack/neighbour contact).
lambda is the coupled-cone outer bound; it is None when the LP message is not 'ok'.
Counts: before = common, after = fing; orig = t=0 only; retry = any of the 7 attempts (same wrists for both).
Modes:
  sample   SAMPLE  PULL N SEED OUT
  halfstep SAMPLE OUT        (for every closing with lambda >= 1 and clear: continue closing in 0.005 steps, lambda run)
  limit_sample SAMPLE INDEX PATTERN OUT  (lambda with friction x2, joint limits x2, lever zero; one hand)
Env as part3_regrip_stance."""
import sys, os, json, time, hashlib
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.abspath(a) if a.endswith('.json') else a for a in sys.argv]   # resolve before the stance import changes cwd
MODE = ARGS[1]
OUT = ARGS[-1]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
def _sha(p): return hashlib.sha256(open(p, 'rb').read()).hexdigest()[:16]
SHAS = dict(closing=_sha(os.path.join(HERE, 'part3_regrip_closing.py')), targeted=_sha(os.path.join(HERE, 'part3_regrip_targeted.py')),
            stance=_sha(os.path.join(HERE, 'part3_regrip_stance.py')))
_g = {'__file__': os.path.join(HERE, 'part3_regrip_targeted.py')}
_saved = sys.argv
sys.argv = ['x', '0.22', '1', '1', '/dev/null']
exec(compile(open(_g['__file__']).read().split('if CONTROL:')[0], 'targeted_head', 'exec'), _g)
sys.argv = _saved
P = _g['P']; place = _g['place']; surface = _g['surface']; pair_candidates = _g['pair_candidates']
seedq = _g['seedq']; REP = _g['REP']; U_C80 = _g['U_C80']
P.PEN_MAX = 0.0026
FB = {'right_hand_thumb_0_link', 'right_hand_thumb_1_link', 'right_hand_thumb_2_link', 'right_hand_index_0_link',
      'right_hand_index_1_link', 'right_hand_middle_0_link', 'right_hand_middle_1_link'}
PATS = ('TI', 'TIM')
FAMS = ('W', 'T', 'N')

def init_open(q0, pattern):
    q = q0.copy()
    for n in P.FINGER: q[P.JQ[n]] = P.OPEN.get(n, 0.0)
    for n, v in P.finger_target(pattern, 0.0).items(): q[P.JQ[n]] = v
    return q

def set_group(q, pattern, g, fg):
    for n, v in P.finger_target(pattern, fg).items():
        if n in P.PATTERNS[pattern][g]: q[P.JQ[n]] = v

def part_contacts(q): return P.contacts_part(q)

def close_per_finger(q0, pattern, ds=0.01):
    q = init_open(q0, pattern)
    if part_contacts(q): return False, 'contact in open posture', q, {}
    touched = {}
    for g in P.PATTERNS[pattern]:
        fg = 0.0
        while True:
            fg += ds
            if fg > 1 + 1e-9: break
            set_group(q, pattern, g, min(fg, 1.0))
            cons = part_contacts(q)
            if any(c['dist'] < -P.PEN_MAX for c in cons): return False, 'penetration in %s' % g, q, touched
            if any(c['robot_body'] not in FB for c in cons): return False, 'non-finger contact in %s' % g, q, touched
            if [c for c in cons if P.group_of(c['robot_body']) == g]:
                touched[g] = round(min(fg, 1.0), 4); break
    if set(touched) < set(P.PATTERNS[pattern]):
        return False, 'a digit never touches', q, touched
    return True, 'ok', q, touched

def common_closure(q0, pattern):
    ok, f, cons, why = P.closure(pattern, q0, n_steps=100)
    if not ok: return False, None, f
    qc = q0.copy()
    for n in P.FINGER: qc[P.JQ[n]] = P.OPEN.get(n, 0.0)
    for n, v in P.finger_target(pattern, f).items(): qc[P.JQ[n]] = v
    return True, qc, f

def clearance_and_lambda(q):
    P.D.qpos[:] = q; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    fm = P.hand_front_margin(q)[0]; rd = P.rack_penetration(q); nbad = len(P.rack_and_neighbour_clearance(q))
    P.D.qpos[:] = q; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    cons = [c for c in part_contacts(q) if c['robot_body'] in FB]
    clear = bool(fm >= 0.010 and rd >= 0.005 and nbad == 0)
    info = dict(front_mm=float(fm * 1e3), rack_mm=float(rd * 1e3), ncon=len(cons))
    if not cons: return clear, None, info
    ctr = np.mean([c['pos'] for c in cons], axis=0); com = P.D.xipos[P.PART_BODY].copy()
    lam, msg = P.moment_lambda(cons, com, ctr, mode='outer')
    info['msg'] = str(msg); info['maxN'] = float(P.LAST_MAXN[0])
    lam_v = float(lam) if str(msg).strip().lower() == 'ok' else None
    return clear, lam_v, info

def ik_stance(wrist, R):
    for st in REP:
        P.set_stance(*st)
        q, ok = P.ik(seedq, wrist, R)
        if ok: return st, q
    return None, None

def set_pull(pull):
    P.set_part(pull); P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)

def eval_attempt(qq, pat):
    c = dict()
    okb, qb, fb = common_closure(qq, pat)
    c['common_ok'] = bool(okb)
    if okb:
        cl, lam, info = clearance_and_lambda(qb); c.update(common_clear=cl, common_lam=lam, common_info=info, common_f=float(fb))
    oka, why, qa, touched = close_per_finger(qq, pat)
    c['fing_ok'] = bool(oka); c['fing_why'] = why
    if oka:
        cl, lam, info = clearance_and_lambda(qa); c.update(fing_clear=cl, fing_lam=lam, fing_info=info, touched=touched)
    return c

def sample_mode(pull, n, seed):
    rng = np.random.default_rng(seed)
    set_pull(pull); V, N = surface(pull)
    com_x = float(P.D.xipos[P.PART_BODY][0]); near = pull >= 0.26
    band = np.where(np.abs(V[:, 0] - com_x) <= 0.04)[0] if near else np.where((V[:, 0] >= -0.13) & (V[:, 0] <= -0.01))[0]
    Vb, Nb = V[band], N[band]
    recs = []; t0 = time.time()
    while len(recs) < n:
        si = int(rng.integers(len(Vb)))
        cands = [(j, f) for j, f in pair_candidates(Vb, Nb, si, near) if f in FAMS]
        if not cands: continue
        j, fam = cands[int(rng.integers(len(cands)))]
        s = Vb[si]; qv = Vb[j]; mid = 0.5 * (s + qv)
        axis = (s - qv) / np.linalg.norm(s - qv)
        roll = float(rng.uniform(-20, 20))
        tilt = [float(v) for v in rng.uniform(-0.4, 0.4, 3) * np.array([0, 1, 1])]
        wrist, R = place(mid, axis, U_C80, roll, tilt)
        st, q = ik_stance(wrist, R)
        rec = dict(fam=fam, site=int(band[si]), partner=int(band[j]), pull=pull, roll=roll, tilt=tilt, mid=mid.tolist(),
                   pinch_axis=axis.tolist(), span_mm=float(np.linalg.norm(s - qv) * 1e3), stance=list(st) if st else None, ik=q is not None)
        jit = []
        for t in range(1, 7):   # drawn whether or not IK succeeds, so the draw sequence does not depend on outcomes
            dw = rng.uniform(-3, 3, 3) * 1e-3
            ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
            dR = Rot.from_rotvec(ax * np.radians(rng.uniform(-3, 3)))
            jit.append((t, wrist + dw, dR.as_matrix() @ R))
        if q is None:
            recs.append(rec); continue
        tries = [(0, wrist, R, q)]
        for t, w2, R2 in jit:
            st2, q2 = ik_stance(w2, R2)
            if q2 is not None: tries.append((t, w2, R2, q2))
        for pat in PATS:
            att = []
            for t, w2, R2, q2 in tries:
                a = dict(t=t, wrist=w2.tolist(), R=R2.tolist()); a.update(eval_attempt(q2, pat)); att.append(a)
            rec[pat] = att
        recs.append(rec)
        if len(recs) % 100 == 0: print(json.dumps(dict(n=len(recs), secs=round(time.time() - t0, 1))), flush=True)
    return dict(pull=pull, seed=seed, n=n, COM_x=com_x, near=near, shas=SHAS, PEN_MAX=P.PEN_MAX, records=recs)

def succ(a, meth):
    return bool(a.get(meth + '_ok') and a.get(meth + '_clear'))

def summary(out):
    R = out['records']; ik = [r for r in R if r.get('ik')]
    print('pull', out['pull'], 'samples', len(R), 'with IK', len(ik), flush=True)
    for pat in PATS:
        def cnt(meth, orig):
            return sum(1 for r in ik if any(succ(a, meth) for a in (r[pat][:1] if orig else r[pat])))
        print(pat, 'common orig', cnt('common', True), 'common retry', cnt('common', False),
              '| fing orig', cnt('fing', True), 'fing retry', cnt('fing', False), flush=True)
        both = sum(1 for r in ik if any(succ(a, 'common') and succ(a, 'fing') for a in r[pat]))
        print('   same-wrist hands closing with both methods', both, flush=True)
    hi = [(round(float(a[m + '_lam']), 3), r['site'], r['fam'], pat, a['t'], m) for r in ik for pat in PATS for a in r[pat]
          for m in ('common', 'fing') if succ(a, m) and (a.get(m + '_lam') or 0) >= 1.0]
    print('closings with lambda >= 1 and clear:', len(hi), sorted(hi, reverse=True)[:8], flush=True)

def trace_candidate(q_hand, pat, meth, ds=0.005, kmax=200):
    if meth == 'common':
        ok, f, _, _ = P.closure(pat, q_hand, n_steps=100)
        base = {g: f for g in P.PATTERNS[pat]}
    else:
        ok, _, _, touched = close_per_finger(q_hand, pat)
        base = dict(touched)
    if not ok: return None
    rows = []
    for k in range(0, kmax + 1):
        qq = init_open(q_hand, pat)
        for g in P.PATTERNS[pat]:
            fg = min(base[g] + k * ds, 1.0)
            set_group(qq, pat, g, fg)
        P.D.qpos[:] = qq; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
        cons_all = part_contacts(qq)
        if any(c['dist'] < -P.PEN_MAX for c in cons_all) or any(c['robot_body'] not in FB for c in cons_all if c['dist'] < 0): break
        clear, lam, info = clearance_and_lambda(qq)
        cons = [c for c in cons_all if c['robot_body'] in FB]
        ctr = np.mean([c['pos'] for c in cons], axis=0).tolist() if cons else None
        bodies = {}
        for c in cons: bodies.setdefault(c['robot_body'], []).append(c['pos'])
        bodies = {b: np.mean(v, axis=0).tolist() for b, v in bodies.items()}
        rows.append(dict(k=k, clear=clear, lam=lam, ctr=ctr, bodies=bodies, maxpen_mm=float(-min(c['dist'] for c in cons_all) * 1e3) if cons_all else 0.0))
        if k == 0: pass
    return rows

def halfstep_mode(src):
    res = []
    for i, rec in enumerate(src['records']):
        if not rec.get('ik'): continue
        set_pull(rec['pull'])
        for pat in PATS:
            for a in rec[pat]:
                for meth in ('common', 'fing'):
                    if not (succ(a, meth) and (a.get(meth + '_lam') or 0) >= 1.0): continue
                    _, q = ik_stance(np.array(a['wrist']), np.array(a['R']))
                    rows = trace_candidate(q, pat, meth)
                    if not rows or rows[0]['lam'] is None: res.append(dict(i=i, pat=pat, t=a['t'], meth=meth, stop_lam=a[meth + '_lam'], note='trace failed')); continue
                    run = []
                    for row in rows:
                        if row['lam'] is None or row['lam'] < 1.0 or not row['clear']: break
                        run.append(row)
                    travel = None
                    # travel: largest displacement of a finger body's contact centroid that is touching at every run step
                    if len(run) > 1:
                        common_b = set(run[0]['bodies']).intersection(*[set(r['bodies']) for r in run[1:]])
                        if common_b:
                            travel = float(max(np.linalg.norm(np.array(run[-1]['bodies'][b]) - np.array(run[0]['bodies'][b])) for b in common_b) * 1e3)
                        else:
                            travel = 0.0
                    res.append(dict(i=i, site=rec['site'], fam=rec['fam'], pull=rec['pull'], pat=pat, t=a['t'], meth=meth,
                                    stop_lam=a[meth + '_lam'], run_steps=len(run), run_travel_mm=travel,
                                    max_pen_mm=max(r['maxpen_mm'] for r in rows), steps_total=len(rows),
                                    pass_half_mm=bool(travel is not None and travel >= 0.5), lam_min_run=(min(r['lam'] for r in run) if run else None)))
    npass = sum(1 for r in res if r.get('pass_half_mm'))
    print('candidates', len(res), 'pass (lambda >= 1 over >= 0.5 mm closing, clear)', npass, flush=True)
    return dict(records=res, shas=SHAS)

if MODE == 'sample':
    pull = float(ARGS[2]); n = int(ARGS[3]); seed = int(ARGS[4])
    out = sample_mode(pull, n, seed)
    json.dump(out, open(OUT, 'w'), indent=1, default=float)
    summary(out)
elif MODE == 'halfstep':
    src = json.load(open(ARGS[2]))
    out = halfstep_mode(src)
    json.dump(out, open(OUT, 'w'), indent=1, default=float)
elif MODE == 'limit_sample':
    src = json.load(open(ARGS[2])); idx = int(ARGS[3]); pat = ARGS[4]  # optional ARGS[5] = attempt t (default 0), OUT last
    rec = src['records'][idx]; set_pull(rec['pull'])
    tsel = int(ARGS[5]) if len(ARGS) > 6 else 0
    a = [x for x in rec[pat] if x['t'] == tsel][0]
    _, q = ik_stance(np.array(a['wrist']), np.array(a['R']))
    ok, why, qa, touched = close_per_finger(q, pat)
    cons = [c for c in part_contacts(qa) if c['robot_body'] in FB]
    P.D.qpos[:] = qa; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    ctr = np.mean([c['pos'] for c in cons], axis=0); com = P.D.xipos[P.PART_BODY].copy()
    def lam(fscale=1.0, mu_scale=1.0, comv=com):
        saved = dict(P.FORCE_LIM); P.FORCE_LIM.update({k: v * fscale for k, v in saved.items()})
        cs2 = [dict(c, fric=[c['fric'][0] * mu_scale, c['fric'][1], c['fric'][2] * mu_scale]) for c in cons]
        try:
            l, msg = P.moment_lambda(cs2, comv, ctr, mode='outer')
        finally:
            P.FORCE_LIM.update(saved)
        return float(l) if str(msg).strip().lower() == 'ok' else None
    res = dict(index=idx, pattern=pat, closes=ok, why=why, touched=touched, n_contacts=len(cons),
               lever_m=float(np.linalg.norm(com - ctr)), needed_moment_Nm=float(np.linalg.norm(np.cross(com - ctr, P.W_VEC))),
               lambda_base=lam(), lambda_friction_x2=lam(mu_scale=2.0), lambda_joint_limits_x2=lam(fscale=2.0), lambda_lever_zero=lam(comv=ctr))
    json.dump(res, open(OUT, 'w'), indent=1, default=float)
    print(res, flush=True)
