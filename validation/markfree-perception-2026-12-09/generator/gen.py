"""Grasp-library generator for the Dex3 hand (CPU only). Usage: python -I gen.py [back_door|pillar|hatch|all]

Candidates: for each closing posture P (block wrap = physics.HAND_ANGLES, flange wrap = FLANGE_FINGERS, pinch =
study PINCH_Q + OVERSHOOT) and each wrist rotation R in a bounded cone around identity (the wrist frame is in the part
frame; yaw of the part is applied at run time), the closing axis a = R @ a_P (thumb pad -> index/middle pads, at
closure). Candidate grasp points: random interior points m of the part; a chord through m along a is the part's
solid interval; both chord ends must be faces whose normal is within 30 deg of +-a (antipodal pinch) and the chord
length must be within the open-hand pad gap (5 mm .. 140 mm). The pick (tool site, grasp_center) is the chord midpoint
plus R @ (S_LOCAL - P_c) (the pad midpoint is placed on the chord).

Filter 1 (kinematic corridor, rig.kin_sweep): the OPEN hand along the pipeline's pre -> enter(.175) -> reach path
must be collision-free (pad-part contact allowed only at the final pose). Reported twice: strict (0 mm) and calibrated
(5 mm; see README: the recorded successful grasps show 0.3-4.2 mm penetrations in this rig).
Filter 2 (dynamic robustness, trial.Dyn): close / lift / extract in the rig with the rack and part in the pocket, under
fixed perturbations (seat +-10 mm x,y; yaw +-12 deg; pick error +-5 mm each axis). Score = share of trials passing.
Stage A: 9 trials for every corridor survivor (capped per posture). Stage B: 27 fresh trials for the top 15 and the
hand-made references.
"""
import sys, os, json, time
import numpy as np, multiprocessing as mp
from scipy.spatial.transform import Rotation as Rot
import rig as RG, scene as S

SEED = 20261209
OUT = '/home/r2r/.local/share/r2r-grasp-lib/generator/out'
TOL_CAL = 0.005
N_POINTS = 1500
CAP_A = 60            # corridor survivors per posture that get stage-A trials
N_A, N_B = 9, 27
TOP_B = 15
GAIN_GEN = 1.5

POSTURES = {'block_wrap': RG.HAND_ANGLES.copy(), 'flange_wrap': RG.FLANGE_FINGERS.copy(),
            'pinch': RG.PINCH_Q + RG.OVERSHOOT}
BLOCK = np.array([.023, -.008, 0.])
FLANGE_OFFSET = np.array([.008427884508189952, .001262757503282772, .007676035597920062])
FLANGE_WRIST = np.array([[.9983863753103657, -.005153609768199605, .05655162155930411],
                         [.008285980469295358, .998435639610392, -.055295714874210165],
                         [-.056178181906253316, .05567507397520554, .9968672419211915]])
REFS = {'back_door': dict(name='back_door_finisher (hand-made)', site=BLOCK, wrist=np.eye(3),
                          shut=RG.HAND_ANGLES.copy(), gain=1.6),
        'pillar': dict(name='lh_upper_b_pillar (hand-made)', site=BLOCK, wrist=np.eye(3),
                       shut=RG.HAND_ANGLES.copy(), gain=1.6),
        'hatch': dict(name='upper_hatch_finisher (hand-made)', site=FLANGE_OFFSET, wrist=FLANGE_WRIST,
                      shut=RG.FLANGE_FINGERS.copy(), gain=1.5)}

def lhs_perts(n, seed):
    rng = np.random.default_rng(seed)
    u = np.stack([(rng.permutation(n) + rng.random(n)) / n for _ in range(7)], 1)
    v = 2 * u - 1
    return [dict(dx=.010 * v[i, 0], dy=.010 * v[i, 1], dyaw=np.radians(12) * v[i, 2],
                 e=.005 * v[i, 3:6]) for i in range(n)]

def cone_rotations():
    out = []
    for rx in (-30, -15, 0, 15, 30):
        for ry in (-20, -10, 0, 10, 20):
            for rz in (-15, 0, 15):
                out.append(Rot.from_euler('xyz', [rx, ry, rz], degrees=True).as_matrix())
    return out

def inside(X, boxes):
    """X (...,3) in the part frame -> bool (...)"""
    ok = np.zeros(X.shape[:-1], bool)
    for c, Rb, h in boxes:
        L = (X - c) @ Rb
        ok |= np.all(np.abs(L) <= h + 1e-9, axis=-1)
    return ok

def axes_and_centres(rig_):
    """Closing axis (wrist frame) and pad midpoint P_c (wrist frame) per posture, at the closed posture."""
    out = {}
    for name, Q in POSTURES.items():
        P = rig_.pad_positions_wrist(Q)
        thumb = P['pad_thumb']; fing = (P['pad_index'] + P['pad_middle']) / 2
        a = (fing - thumb); span = np.linalg.norm(a); a = a / span
        out[name] = dict(a=a, Pc=(thumb + fing) / 2, span_closed=float(span))
    return out

def generate(part, rig_, boxes):
    rng = np.random.default_rng(SEED)
    lo = np.min([c - h for c, _, h in boxes], 0); hi = np.max([c + h for c, _, h in boxes], 0)
    X = lo + (hi - lo) * rng.random((N_POINTS, 3))
    X = X[inside(X, boxes)]
    sgrid = np.arange(-.06, .06 + 1e-9, .001); i0 = 60
    axc = axes_and_centres(rig_)
    cands = []
    rots = cone_rotations()
    for pi, pname in enumerate(POSTURES):
        a_w = axc[pname]['a']; Pc = axc[pname]['Pc']
        for oi, R in enumerate(rots):
            a = R @ a_w                                              # closing axis in the part frame
            Y = X[:, None, :] + sgrid[None, :, None] * a[None, None, :]
            ins = inside(Y, boxes)                                   # (N, 121)
            ok0 = ins[:, i0]
            outp = ~ins[:, i0 + 1:]; outm = ~ins[:, :i0][:, ::-1]
            hp, hm = outp.any(1), outm.any(1)
            fp = np.where(hp, outp.argmax(1), 0); fm = np.where(hm, outm.argmax(1), 0)
            sp_in = sgrid[i0 + fp]                                  # last inside sample on the + side
            sm_in = sgrid[i0 - fm]                                  # last inside sample on the - side
            L = sp_in - sm_in
            good = ok0 & hp & hm & (L >= .005) & (L <= .14)
            idx = np.where(good)[0]
            for k in idx:
                q_p = X[k] + sp_in[k] * a; q_m = X[k] + sm_in[k] * a
                cands.append(dict(posture=pname, oi=oi, R=R, a=a, qp=q_p, qm=q_m,
                                  mid=X[k] + (sp_in[k] + sm_in[k]) / 2 * a, L=float(L[k]), Pc=Pc))
    # normals at the chord ends (inside-indicator gradient) and antipodal test
    keep = []
    eps = .002
    for c in cands:
        ok = True
        for q in (c['qp'], c['qm']):
            g = np.zeros(3)
            for e in np.eye(3):
                g += e * (float(inside(q + eps * e, boxes)) - float(inside(q - eps * e, boxes)))
            if np.linalg.norm(g) < 1e-9 or abs(g @ c['a']) / np.linalg.norm(g) < np.cos(np.radians(30)):
                ok = False; break
        if ok:
            keep.append(c)
    # pick = part-frame tool site; dedupe on (posture, orientation, 2 mm grid)
    seen = {}; out = []
    for c in keep:
        site = c['mid'] + c['R'] @ (RG.S_LOCAL - c['Pc'])
        key = (c['posture'], c['oi'], tuple(np.round(site / .002).astype(int)))
        if key in seen: continue
        seen[key] = True
        out.append(dict(posture=c['posture'], oi=c['oi'], site=site, wrist=c['R'], L=c['L'],
                        shut=POSTURES[c['posture']], gain=GAIN_GEN))
    return out

# ---- worker side ------------------------------------------------------------------------------------------------
_K = None; _D = None; _SEAT = None
def _init(part):
    global _K, _D, _SEAT
    import trial
    _K = RG.Rig(part, dynamic=False, margin=0.)
    _D = trial.Dyn(part)
    _SEAT = S.seat_pose(part)

def _corridor(task):
    site, wrist, shut = task
    pos, yaw = _SEAT
    Rz = Rot.from_euler('z', yaw).as_matrix()
    pick = pos + Rz @ site; R = Rz @ wrist
    res = {}
    for label, tol in (('strict', 0.), ('cal', TOL_CAL)):
        ok, why, _ = _K.kin_sweep(R, pick, np.zeros(7), travels=(.175,), tol=tol)
        res[label] = dict(ok=bool(ok), why=why)
    return res

def _dyn(task):
    entry, perts = task
    return [_D.run(entry, p) for p in perts]

def _entry_to_json(e):
    return dict(grasp='flange', hand_shut=[round(float(v), 6) for v in e['shut']],
                pick_offset=[round(float(v), 5) for v in e['site']],
                wrist=[[round(float(v), 6) for v in row] for row in np.asarray(e['wrist'])],
                finger_gain=float(e['gain']))

def run_family(fam, pool_procs=30):
    part = S.SEAT[fam]
    t0 = time.time()
    boxes = S.part_boxes(part)
    rig_ = RG.Rig(part, dynamic=False, margin=0.)
    cands = generate(part, rig_, boxes)
    t_gen = time.time() - t0
    print(f'[{fam}] {len(boxes)} boxes; candidates after chord+antipodal+dedupe: {len(cands)} ({t_gen:.1f}s)', flush=True)
    ctx = mp.get_context('fork')
    with ctx.Pool(pool_procs, initializer=_init, initargs=(part,)) as pool:
        t1 = time.time()
        cor = pool.map(_corridor, [(c['site'], c['wrist'], c['shut']) for c in cands], chunksize=8)
        t_cor = time.time() - t1
        for c, r in zip(cands, cor):
            c['corridor'] = r
        surv = {p: [c for c in cands if c['posture'] == p and c['corridor']['cal']['ok']] for p in POSTURES}
        n_strict = sum(c['corridor']['strict']['ok'] for c in cands)
        n_cal = sum(c['corridor']['cal']['ok'] for c in cands)
        print(f'[{fam}] corridor: strict {n_strict}, calibrated {n_cal} of {len(cands)} ({t_cor:.1f}s)', flush=True)
        rng = np.random.default_rng(SEED + 7)
        pick_a = []
        for p in POSTURES:
            s = surv[p]
            if len(s) > CAP_A:
                sel = rng.choice(len(s), CAP_A, replace=False); s = [s[i] for i in sorted(sel)]
            pick_a += s
        perts_a = lhs_perts(N_A, SEED + 11)
        t2 = time.time()
        refs = {}
        tasks_a = [(_entry_to_json(c) | dict(shut=c['shut'], site=c['site'], wrist=c['wrist'], gain=c['gain']), perts_a)
                   for c in pick_a]
        ref_e = REFS[fam]
        tasks_a.append((dict(shut=ref_e['shut'], gain=ref_e['gain'], site=ref_e['site'], wrist=ref_e['wrist']), perts_a))
        res_a = pool.map(_dyn, tasks_a, chunksize=1)
        t_a = time.time() - t2
        for c, rs in zip(pick_a, res_a[:-1]):
            c['A'] = dict(score=float(np.mean([r['ok'] for r in rs])), trials=rs)
        ref_a = res_a[-1]
        print(f'[{fam}] stage A: {len(pick_a)} candidates x {N_A} trials ({t_a:.1f}s); reference A score '
              f'{np.mean([r["ok"] for r in ref_a]):.2f}', flush=True)
        ranked = sorted(pick_a, key=lambda c: (-c['A']['score'], np.mean([r['slip_mm'] for r in c['A']['trials']])))
        top = ranked[:TOP_B]
        perts_b = lhs_perts(N_B, SEED + 23)
        tasks_b = [(dict(shut=c['shut'], gain=c['gain'], site=c['site'], wrist=c['wrist']), perts_b) for c in top]
        tasks_b.append((dict(shut=ref_e['shut'], gain=ref_e['gain'], site=ref_e['site'], wrist=ref_e['wrist']), perts_b))
        t3 = time.time()
        res_b = pool.map(_dyn, tasks_b, chunksize=1)
        t_b = time.time() - t3
    for c, rs in zip(top, res_b[:-1]):
        c['B'] = dict(score=float(np.mean([r['ok'] for r in rs])), trials=rs)
    ref_b = res_b[-1]
    refrec = dict(name=ref_e['name'], corridor=None, A=float(np.mean([r['ok'] for r in ref_a])),
                  B=float(np.mean([r['ok'] for r in ref_b])), trials_B=ref_b)
    total = time.time() - t0
    summary = dict(family=fam, part=part, n_candidates=len(cands), n_corridor_strict=int(n_strict),
                   n_corridor_cal=int(n_cal), n_stage_A=len(pick_a), top_B=len(top),
                   reference=refrec, timing_s=dict(generate=round(t_gen, 1), corridor=round(t_cor, 1),
                                                   stageA=round(t_a, 1), stageB=round(t_b, 1), total=round(total, 1)),
                   top=[dict(entry=_entry_to_json(c), posture=c['posture'], L_mm=round(1000 * c['L'], 1),
                             A=round(c['A']['score'], 3), B=round(c['B']['score'], 3)) for c in top],
                   ranked_A=[dict(posture=c['posture'], A=round(c['A']['score'], 3), site=np.round(c['site'], 4).tolist())
                             for c in ranked[:30]])
    os.makedirs(OUT, exist_ok=True)
    with open(f'{OUT}/{fam}.json', 'w') as f:
        json.dump(summary, f, indent=1)
    print(f'[{fam}] stage B top: {[round(c["B"]["score"], 2) for c in top[:5]]}; reference B {refrec["B"]:.2f}; '
          f'total {total:.0f}s', flush=True)
    return summary

if __name__ == '__main__':
    fams = sys.argv[1:] or ['pillar']
    if fams == ['all']:
        fams = ['pillar', 'back_door', 'hatch']
    for f in fams:
        run_family(f)
