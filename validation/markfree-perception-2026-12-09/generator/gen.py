"""Grasp-library generator for the Dex3 hand (CPU only). Usage: python -I gen.py [back_door|pillar|hatch|all]

Seats: the recorded start poses of the gate orders (pillar = part_08 / order 0, hatch = part_09 / order 1, back door =
part_07 / order 2). The corridor model's part body is moved to the recorded pose (the scene.xml pose differs by 2-8 mm
and up to 6 deg). Robustness trials use arm_rig.trial (compliant arm, full recorded scene, plant PD on all 43
actuators), with the plant-derived limits of gate.py (out/plant_table.json).

Candidates: for each closing posture P (block wrap = physics.HAND_ANGLES, flange wrap = FLANGE_FINGERS, pinch =
study PINCH_Q + OVERSHOOT) and each wrist rotation R in a bounded cone around identity (the wrist frame is in the part
frame), the closing axis a = R @ a_P (thumb pad -> index/middle pads, at closure). Candidate grasp points: random interior
points m of the part; a chord through m along a is the part's solid interval; both chord ends must be faces whose normal
is within 30 deg of +-a and the chord length must be within 5 mm .. 140 mm. The pick (tool site, grasp_center) is the chord
midpoint plus R @ (S_LOCAL - P_c). Finger gain = the family's reference gain.

Filter 1 (corridor, rig.kin_sweep): the OPEN hand along the pipeline path reach_pre -> enter(.175) -> reach must be
collision-free. Reported strict (0 mm) and calibrated (5 mm).
Filter 2 (robustness, arm_rig.trial): close / lift / extract on the recorded clock. Perturbations (LHS): seat +-10 mm
x,y, yaw +-12 deg, pick error +-5 mm per axis. A trial passes if arm_rig's criteria pass (lifted, extracted, not
dropped, slip and rotation within the plant limits) and the IK residual at every phase boundary is <= IK_MAX_MM
(otherwise the trial fails and is counted in ik_fail).
Stage A: N_A trials per survivor (CAP_A survivors per posture, random). Stage B: N_B fresh trials for the top TOP_B by
stage A and for the hand-made reference. Final ranking: stage B score, then median slip, then median rotation.
Output: out/gen_<family>.json.
"""
import os, sys, json, time
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)                       # gate.py reads its files relative to the generator directory
sys.path.insert(0, HERE)
for _v in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np, multiprocessing as mp
from scipy.spatial.transform import Rotation as Rot
import rig as RG, scene as S, arm_rig, gate
from hulls import HullSet

SEED = 20261209
OUT = os.environ.get('GEN_OUT', '/home/r2r/.local/share/r2r-grasp-lib/generator/out')
FAMILIES_JSON = os.path.normpath(os.path.join(HERE, '..', 'newpart', 'families.json'))


def pick_bound(fam):
    """pick_offset_max_m (m) of the registry family whose generator_family is fam, or None when that entry sets no bound
    (the box families). Read from newpart/families.json; a missing file means no bound."""
    try:
        with open(FAMILIES_JSON) as f:
            doc = json.load(f)
    except (FileNotFoundError, ValueError):
        return None
    for name, e in doc.get('families', {}).items():
        if e.get('generator_family', name) == fam and 'pick_offset_max_m' in e:
            return float(e['pick_offset_max_m'])
    return None

POOL = int(os.environ.get('GEN_POOL', '16'))       # worker processes (CPU); the gate and trim runs use 6
# Mesh mode (family 'trim'): the Nissan trim as a hull set (0.77 scale, 561 tight hulls, frozen fork, read only).
TRIM_HULL_DIR = ('/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-trim-ia/sim_kitting/fullstack/'
                 'mesh_parts/trim077t')
COS30 = np.cos(np.radians(30))
TOL_CAL = 0.005
N_POINTS = 1500
CAP_A = 60            # corridor survivors per posture that get stage-A trials
N_A, N_B = 9, 27
TOP_B = 15
IK_MAX_MM = 3.0       # an IK position residual above this at a phase boundary fails the trial
IK_MAX_ANG_DEG = 2.0  # an IK orientation residual above this at a phase boundary fails the trial

FAMILY_PARAMS = {'trim': dict(chord_min=.0025)}    # mesh mode only; box families use generate() and its literal 5 mm
SEAT = {'back_door': 'part_07', 'pillar': 'part_08', 'hatch': 'part_09', 'trim': 'part_08'}
ORDER = {'pillar': 0, 'hatch': 1, 'back_door': 2, 'trim': 0}  # gate orders of the seats above (trim: the pillar slot)
PREFIX = {'pillar': 'lh_upper_', 'hatch': 'upper_hat', 'back_door': 'back_door',
          'trim': 'lh_upper_'}   # plant_table keys; trim uses the PILLAR's plant table (borrowed thresholds)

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
                      shut=RG.FLANGE_FINGERS.copy(), gain=1.5),
        # trim: the PILLAR's hand-made grasp, borrowed as a reference only (not a trim grasp)
        'trim': dict(name='lh_upper_b_pillar (hand-made, borrowed for trim)', site=BLOCK, wrist=np.eye(3),
                     shut=RG.HAND_ANGLES.copy(), gain=1.6)}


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


def generate(part, rig_, boxes, gain):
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
            for k in np.where(good)[0]:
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
        if key in seen:
            continue
        seen[key] = True
        out.append(dict(posture=c['posture'], oi=c['oi'], site=site, wrist=c['R'], L=c['L'],
                        shut=POSTURES[c['posture']], gain=gain))
    return out


def generate_mesh(rig_, hs, gain, chord_min=.005):
    """Mesh mode (hull set). Same postures, wrist cone, closing axes, pick rule, 5..140 mm chord rule, 30 deg normal
    rule and dedupe as generate(), but the candidate chords are taken on the part's real surface:
      S = a point sampled area-weighted on an exposed hull facet (hulls.HullSet.surface_samples), with its outward
          facet normal n; the chord leaves S into the solid along d = -sign(n.a) a, so |n.a| >= cos 30 is required;
      the far end is the exact exit of the hull union along d (hulls.HullSet.chord): T = chord length, and nE = the
          outward normal of the facet where it ends (must be within 30 deg of +-a).
    The pick is the chord midpoint S + d T/2 plus R @ (S_LOCAL - P_c), as in box mode. No mesh winding, no signed
    distance of the raw scan and no finite-difference normals are used. Returns (candidates, diagnostics)."""
    rng = np.random.default_rng(SEED)
    Sp, Sn = hs.surface_samples(N_POINTS, rng)
    axc = axes_and_centres(rig_)
    rots = cone_rotations()
    diag = dict(surface_points=int(len(Sp)), chord_min_mm=round(1000 * chord_min, 3), start_normal_ok=0,
                chord_length_ok=0, exit_normal_ok=0)
    T_all = []
    cands = []
    for pname in POSTURES:
        a_w = axc[pname]['a']; Pc = axc[pname]['Pc']
        for oi, R in enumerate(rots):
            a = R @ a_w                                            # closing axis in the part frame
            dn = Sn @ a
            idx = np.where(np.abs(dn) >= COS30)[0]
            diag['start_normal_ok'] += int(len(idx))
            if len(idx) == 0:
                continue
            D = -np.sign(dn[idx])[:, None] * a[None, :]
            T, nE, _ = hs.chord(Sp[idx], D)
            T_all.append(T)
            okL = (T >= chord_min) & (T <= .14)
            okE = np.abs(nE @ a) >= COS30
            # the far end must be a real exit: the solid does not continue 1.5 mm past it (no sub-mm gap crossing)
            okG = ~hs.inside(Sp[idx] + (T + 1.5e-3)[:, None] * D)
            diag['chord_length_ok'] += int(okL.sum())
            diag['exit_normal_ok'] += int((okL & okE & okG).sum())
            for r in np.where(okL & okE & okG)[0]:
                s = Sp[idx[r]]; d = D[r]; t = T[r]
                cands.append(dict(posture=pname, oi=oi, R=R, qp=s, qm=s + t * d, mid=s + t / 2 * d, L=float(t), Pc=Pc,
                                  start=s, end=s + t * d))
    diag['chord_length_hist_mm'] = {}
    if T_all:
        Tm = 1000 * np.concatenate(T_all)
        edges = [0, 1, 2, 3, 4, 5, 6, 8, 10, 15, 20, 40, 140, 1e9]
        h, _ = np.histogram(Tm[Tm > 0], bins=edges)
        diag['chord_length_hist_mm'] = {f'[{edges[i]},{edges[i + 1]})': int(h[i]) for i in range(len(h))}
    diag['candidates_before_dedupe'] = len(cands)
    seen = {}; out = []
    for c in cands:
        site = c['mid'] + c['R'] @ (RG.S_LOCAL - c['Pc'])
        key = (c['posture'], c['oi'], tuple(np.round(site / .002).astype(int)))
        if key in seen:
            continue
        seen[key] = True
        out.append(dict(posture=c['posture'], oi=c['oi'], site=site, wrist=c['R'], L=c['L'],
                        shut=POSTURES[c['posture']], gain=gain, mid=c['mid'], start=c['start'], end=c['end']))
    diag['candidates'] = len(out)
    return out, diag


def recorded_seat(k):
    """Recorded part pose (world position, rotation) at the start of order k's reach_pre (the robot's start state)."""
    r = arm_rig.ArmRig(tick_order=k)
    s0 = int(r.phase_ticks(k)[0])
    q = r.tr['qpos'][s0]
    x = q[r.pq + 3:r.pq + 7]                                      # wxyz
    return q[r.pq:r.pq + 3].copy(), Rot.from_quat([x[1], x[2], x[3], x[0]]).as_matrix()


# ---- worker side ------------------------------------------------------------------------------------------------
_K = None; _R = None; _LIM = None; _K_ORDER = None; _SEAT = None; _TRIAL_KW = {}; _DIAG = False


def _init(fam, k, pos, Rs, hull_dir=None):
    global _K, _R, _LIM, _K_ORDER, _SEAT, _TRIAL_KW, _DIAG
    _TRIAL_KW = {}
    _DIAG = bool(hull_dir)                        # mesh mode only: corridor failures record what the hand touched
    part = SEAT[fam]
    _K = RG.Rig(part, dynamic=False, margin=0., hull_dir=hull_dir)
    _R = arm_rig.ArmRig(tick_order=k, hull_dir=hull_dir)
    qs = _R.tr['qpos'][int(_R.phase_ticks(k)[0])]                 # recorded state at reach_pre start
    for name in [_K.m.body(i).name for i in range(_K.m.nbody)]:  # every part in the corridor model, not only the active one
        if not (name.startswith('part_') and name.count('_') == 1):
            continue
        try:
            a = int(_R.M.joint(name + '_free').qposadr[0])
        except KeyError:
            continue
        bid = _K.m.body(name).id
        _K.m.body_pos[bid] = qs[a:a + 3]
        _K.m.body_quat[bid] = qs[a + 3:a + 7]
    if hull_dir:                                  # mesh mode: the active part sits at its settled hull-set pose
        bid = _K.m.body(part).id
        _K.m.body_pos[bid] = pos
        _K.m.body_quat[bid] = RG.quat_wxyz(Rs)
        _TRIAL_KW = dict(seat=(pos, Rs), full_rot=True)
    _SEAT = (pos, Rs)
    sl, rl, ll = gate.limits(PREFIX[fam])
    _LIM = dict(slip=sl / 1000, rot=rl, lift=ll / 1000)
    _K_ORDER = k


def _corridor(task):
    site, wrist, shut = task
    pos, Rs = _SEAT
    pick = pos + Rs @ site; R = Rs @ wrist
    res = {}
    for label, tol in (('strict', 0.), ('cal', TOL_CAL)):
        ok, why, _ = _K.kin_sweep(R, pick, np.zeros(7), travels=(.175,), tol=tol)
        res[label] = dict(ok=bool(ok), why=why)
        if _DIAG and not ok:
            # kin_sweep returns at the pose that failed, so the rig still holds that pose. Record where it failed:
            # the phase (from the site offset to the pick), and the top-level bodies in contact there (pad contacts
            # included: a pad on the trim is a path contact with n_pad_part > 0 and touch == ['part_08'])
            pad_part, other = _K.hand_contact_report()
            pad_part = [c for c in pad_part if c[2] < -tol]; other = [c for c in other if c[2] < -tol]
            # at the final pose only 'other' contacts fail the check (pad-on-part is the grasp), so only they are listed
            cont = other if res[label]['why'] == 'final_other_contact' else pad_part + other
            tops = [_top_body(_K.m, _K.m.geom_bodyid[o]) for _, o, _ in cont]
            res[label]['touch'] = sorted(set(tops))
            res[label]['classes'] = sorted(set(_body_class(t, _K.active) for t in tops))
            res[label]['n_pad_part'] = len(pad_part)
            res[label]['phase'] = _phase_of_pose(_K, R, pick)
    return res


def _top_body(m, bid):
    """Name of the top-level (worldbody child) body that contains body bid."""
    while m.body_parentid[bid] != 0:
        bid = m.body_parentid[bid]
    return m.body(bid).name or 'world'


def _body_class(name, active):
    """trim = the active part; rack = source_cart; neighbour = another part_*; hall / floor / other otherwise."""
    if name == active:
        return 'trim'
    if name == 'source_cart':
        return 'rack'
    if name.startswith('part_'):
        return 'neighbour'
    return 'hall_floor' if name in ('assembly_hall', 'world') else 'other'


def _phase_of_pose(rig, R, pick):
    """Phase of the failing pose in kin_sweep's path (rig.kin_sweep, travel .175): the site offset from the pick is
    reach_pre at (-APPROACH, 0, PRE_Z); 'enter' while z is still PRE_Z (enter segment, incl. its end); 'final' at the
    pick; 'reach' otherwise."""
    site = rig.d.qpos[rig.free:rig.free + 3] + R @ RG.S_LOCAL
    off = site - pick
    if np.linalg.norm(off - np.array([-RG.APPROACH, 0, RG.PRE_Z])) < 1e-6:
        return 'reach_pre'
    if abs(off[2] - RG.PRE_Z) < 1e-6:
        return 'enter'
    if np.linalg.norm(off) < 1e-6:
        return 'final'
    return 'reach'


def _dyn(task):
    entry, perts = task
    out = []
    for p in perts:
        r = arm_rig.trial(_R, entry, p, _K_ORDER, use_delta=True, bus_hand=False,
                          slip_lim=_LIM['slip'], rot_lim=_LIM['rot'], lift_lim=_LIM['lift'], **_TRIAL_KW)
        ik_max = float(max(r['ik_resid_mm']))
        ang_max = float(max(r['ik_ang_deg']))
        # IK must be solved (position and orientation) at every boundary. The compliant arm's reach-end site lag
        # (6-12 mm, also for the reference) is physics, not an IK failure: it is reported (track_re_mm), not gated.
        ik_ok = bool(ik_max <= IK_MAX_MM and ang_max <= IK_MAX_ANG_DEG)
        out.append(dict(ok=bool(r['ok'] and ik_ok), ik_ok=ik_ok, ik_max_mm=round(ik_max, 2),
                        ik_ang_max_deg=round(ang_max, 2), track_re_mm=r['track_re_mm'], track_cl_mm=r['track_cl_mm'],
                        lifted=bool(r['lifted']), extracted=bool(r['extracted']), dropped=bool(r['dropped']),
                        lift_mm=float(r['lift_mm']), slip_mm=float(r['slip_end_mm']), rot_deg=float(r['rot_end_deg']),
                        gslip_mm=float(r['grasp_slip_end_mm']), gslip_max_mm=float(r['grasp_slip_max_mm'])))
    return out


def stats(rs):
    return dict(n=len(rs), score=round(float(np.mean([r['ok'] for r in rs])), 3),
                ik_fail=int(sum(not r['ik_ok'] for r in rs)),
                slip_med_mm=round(float(np.median([r['slip_mm'] for r in rs])), 2),
                rot_med_deg=round(float(np.median([r['rot_deg'] for r in rs])), 2),
                lift_med_mm=round(float(np.median([r['lift_mm'] for r in rs])), 2))


def _entry_json(c):
    return dict(posture=c['posture'], pick_offset_part_m=[round(float(v), 5) for v in c['site']],
                wrist_part=[[round(float(v), 6) for v in row] for row in np.asarray(c['wrist'])],
                hand_shut=[round(float(v), 6) for v in c['shut']], finger_gain=float(c['gain']))


def run_family(fam, pool_procs=16, hull_dir=None, chord_min=None, out_name=None, corridor_only=False, force=False):
    """hull_dir None: box mode (unchanged). hull_dir set: mesh mode (the part is the hull set; seat = its settled pose).
    chord_min (mesh mode only): minimum chord, default FAMILY_PARAMS[fam] else 5 mm. out_name: JSON file name in OUT
    (default gen_<fam>.json; corridor_only default corridor_<fam>.json). corridor_only (mesh mode): stop after the
    corridor, write the per-candidate corridor records to out_name, and return before stage A (no robustness trials).
    force: the trim family refuses to overwrite an existing output file (checked before any compute) unless force=True;
    the default name gen_trim.json is therefore protected, a new out_name is not."""
    part = SEAT[fam]; k = ORDER[fam]
    if corridor_only and not hull_dir:
        raise ValueError('corridor_only is for mesh mode (hull_dir) only')
    target = f'{OUT}/{out_name or ("corridor_" if corridor_only else "gen_") + fam + ".json"}'
    if fam == 'trim' and os.path.exists(target) and not force:
        raise FileExistsError(f'{target} exists; refusing to overwrite (pass force=True / --force, or a new --out name)')
    if hull_dir and chord_min is None:
        chord_min = FAMILY_PARAMS.get(fam, {}).get('chord_min', .005)
    t0 = time.time()
    seat_info = None
    if hull_dir:
        hs = HullSet(hull_dir)
        pos, Rs, speed, tilt, rot = arm_rig.settle_part(arm_rig.ArmRig(tick_order=k, hull_dir=hull_dir), k)
        seat_info = dict(settled_pos=np.round(pos, 5).tolist(), tilt_from_z_deg=round(tilt, 3),
                         rot_from_recorded_deg=round(rot, 3), residual_speed_m_s=round(speed, 6))
        print(f'[{fam}] settled seat: pos {np.round(pos, 4).tolist()} tilt {tilt:.2f} deg, rot from recorded '
              f'{rot:.2f} deg, speed {speed:.4f} m/s', flush=True)
    else:
        pos, Rs = recorded_seat(k)
        boxes = S.part_boxes(part)
    rig_ = RG.Rig(part, dynamic=False, margin=0., hull_dir=hull_dir)
    ref_e = REFS[fam]
    if hull_dir:
        cands, mdiag = generate_mesh(rig_, hs, ref_e['gain'], chord_min=chord_min)
        print(f'[{fam}] mesh: {hs.H} hulls, {len(hs.Fo)} facets; surface points {mdiag["surface_points"]}; '
              f'start normals ok {mdiag["start_normal_ok"]}; chord {1000 * chord_min:g}-140 mm ok {mdiag["chord_length_ok"]}; '
              f'exit normal ok {mdiag["exit_normal_ok"]}', flush=True)
    else:
        cands = generate(part, rig_, boxes, ref_e['gain'])
    bound = pick_bound(fam)
    if bound is not None:              # annotate only (no candidate is dropped); box families have no bound, no change
        for c in cands:
            c['within_pick_bound'] = bool(np.linalg.norm(np.round(c['site'], 5)) <= bound)   # as select.py reads it (5 dp)
    t_gen = time.time() - t0
    if not hull_dir:
        print(f'[{fam}] {part} order {k}; {len(boxes)} boxes; candidates: {len(cands)} ({t_gen:.1f}s)', flush=True)
    else:
        print(f'[{fam}] {part} order {k}; hull set; candidates: {len(cands)} ({t_gen:.1f}s)', flush=True)
    ctx = mp.get_context('fork')
    with ctx.Pool(pool_procs, initializer=_init, initargs=(fam, k, pos, Rs, hull_dir)) as pool:
        t1 = time.time()
        cor = pool.map(_corridor, [(c['site'], c['wrist'], c['shut']) for c in cands], chunksize=8)
        t_cor = time.time() - t1
        for c, r in zip(cands, cor):
            c['corridor'] = r
        surv = {p: [c for c in cands if c['posture'] == p and c['corridor']['cal']['ok']] for p in POSTURES}
        n_strict = sum(c['corridor']['strict']['ok'] for c in cands)
        n_cal = sum(c['corridor']['cal']['ok'] for c in cands)
        print(f'[{fam}] corridor: strict {n_strict}, calibrated {n_cal} of {len(cands)} ({t_cor:.1f}s)', flush=True)
        if corridor_only:
            rec = dict(family=fam, part=part, hull_dir=hull_dir, chord_min_mm=round(1000 * chord_min, 3),
                       candidates_before_dedupe=mdiag['candidates_before_dedupe'], n_candidates=len(cands),
                       n_corridor_strict=int(n_strict), n_corridor_cal=int(n_cal), timing_s=dict(corridor=round(t_cor, 1)),
                       records=[dict(posture=c['posture'], oi=c['oi'], site=np.round(c['site'], 5).tolist(),
                                     mid=np.round(c['mid'], 5).tolist(), start=np.round(c['start'], 5).tolist(),
                                     end=np.round(c['end'], 5).tolist(), L_mm=round(1000 * c['L'], 2),
                                     wrist=np.round(c['wrist'], 6).tolist(), corridor=c['corridor']) for c in cands])
            if bound is not None:
                for r, c in zip(rec['records'], cands):
                    r['within_pick_bound'] = c['within_pick_bound']
                rec['pick_bound'] = dict(pick_offset_max_m=bound, source='newpart/families.json', candidates=int(sum(
                    c['within_pick_bound'] for c in cands)), of=len(cands), corridor_strict=int(sum(
                    c['within_pick_bound'] for c in cands if c['corridor']['strict']['ok'])), corridor_cal=int(sum(
                    c['within_pick_bound'] for c in cands if c['corridor']['cal']['ok'])))
            os.makedirs(OUT, exist_ok=True)
            with open(f'{OUT}/{out_name or "corridor_" + fam + ".json"}', 'w') as f:
                json.dump(rec, f, default=float)
            print(f'[{fam}] corridor-only: wrote {len(cands)} records; stopping before stage A', flush=True)
            return rec
        rng = np.random.default_rng(SEED + 7)
        pick_a = []
        for p in POSTURES:
            s = surv[p]
            if len(s) > CAP_A:
                sel = rng.choice(len(s), CAP_A, replace=False); s = [s[i] for i in sorted(sel)]
            pick_a += s
        perts_a = lhs_perts(N_A, SEED + 11)
        ref_entry = dict(shut=ref_e['shut'], gain=ref_e['gain'], site=ref_e['site'], wrist=ref_e['wrist'])
        t2 = time.time()
        tasks_a = [(dict(shut=c['shut'], gain=c['gain'], site=c['site'], wrist=c['wrist']), perts_a) for c in pick_a]
        res_a = pool.map(_dyn, tasks_a + [(ref_entry, perts_a)], chunksize=1)
        t_a = time.time() - t2
        for c, rs in zip(pick_a, res_a[:-1]):
            c['A'] = stats(rs)
        ref_a = stats(res_a[-1])
        print(f'[{fam}] stage A: {len(pick_a)} candidates x {N_A} trials ({t_a:.1f}s); reference A {ref_a["score"]}',
              flush=True)
        ranked = sorted(pick_a, key=lambda c: (-c['A']['score'], c['A']['slip_med_mm'], c['A']['rot_med_deg']))
        top = ranked[:TOP_B]
        perts_b = lhs_perts(N_B, SEED + 23)
        t3 = time.time()
        tasks_b = [(dict(shut=c['shut'], gain=c['gain'], site=c['site'], wrist=c['wrist']), perts_b) for c in top]
        res_b = pool.map(_dyn, tasks_b + [(ref_entry, perts_b)], chunksize=1)
        t_b = time.time() - t3
    for c, rs in zip(top, res_b[:-1]):
        c['B_trials'] = rs
        c['B'] = stats(rs)
    ref_b_trials = res_b[-1]
    ref_b = stats(ref_b_trials)
    top = sorted(top, key=lambda c: (-c['B']['score'], c['B']['slip_med_mm'], c['B']['rot_med_deg']))
    total = time.time() - t0
    summary = dict(family=fam, part=part, seat_order=k, recorded_seat_pos=np.round(pos, 4).tolist(),
                   limits=dict(zip(('slip_lim_mm', 'rot_lim_deg', 'lift_lim_mm'), gate.limits(PREFIX[fam]))),
                   ik_max_mm=IK_MAX_MM, n_candidates=len(cands), n_corridor_strict=int(n_strict),
                   n_corridor_cal=int(n_cal), n_stage_A=len(pick_a), cap_A=CAP_A, N_A=N_A, N_B=N_B, top_B=len(top),
                   reference=dict(name=ref_e['name'], entry=_entry_json(dict(ref_entry, posture='hand_made')),
                                  A=ref_a, B=ref_b, trials_B=ref_b_trials),
                   timing_s=dict(generate=round(t_gen, 1), corridor=round(t_cor, 1), stageA=round(t_a, 1),
                                 stageB=round(t_b, 1), total=round(total, 1), pool_workers=pool_procs),
                   top=[dict(rank=i + 1, entry=_entry_json(c), A=c['A'], B=c['B'], L_mm=round(1000 * c['L'], 1),
                             B_trials=c['B_trials']) for i, c in enumerate(top)],
                   ranked_A=[dict(posture=c['posture'], A=c['A'], site=np.round(c['site'], 4).tolist())
                             for c in ranked[:30]])
    if bound is not None:
        for entry_out, c in zip(summary['top'], top):
            entry_out['within_pick_bound'] = c['within_pick_bound']
        pb = lambda L: int(sum(c['within_pick_bound'] for c in L))
        summary['pick_bound'] = dict(pick_offset_max_m=bound, source='newpart/families.json', candidates=pb(cands),
                                     of=len(cands), corridor_strict=pb([c for c in cands if c['corridor']['strict']['ok']]),
                                     corridor_cal=pb([c for c in cands if c['corridor']['cal']['ok']]), stage_A=pb(pick_a),
                                     top_B=pb(top))
    if hull_dir:      # mesh mode only (box-mode keys and values are unchanged; B_trials gained the gslip keys)
        far = lambda L: int(sum(np.linalg.norm(c['site']) > .06 for c in L))   # part_library.set_override rule
        far10 = lambda L: int(sum(np.linalg.norm(c['site']) > .10 for c in L))  # per-family max in newpart-ib
        summary['mesh'] = dict(hull_dir=hull_dir, n_hulls=hs.H, n_facets=int(len(hs.Fo)), seat=seat_info,
                               candidate_gen=mdiag, pick_offset_gt_60mm=dict(
                                   candidates=far(cands), corridor_strict=far([c for c in cands if c['corridor']['strict']['ok']]),
                                   corridor_cal=far([c for c in cands if c['corridor']['cal']['ok']]),
                                   stage_A=far(pick_a), top_B=far(top)),
                               pick_offset_gt_100mm=dict(
                                   candidates=far10(cands), corridor_strict=far10([c for c in cands if c['corridor']['strict']['ok']]),
                                   corridor_cal=far10([c for c in cands if c['corridor']['cal']['ok']]),
                                   stage_A=far10(pick_a), top_B=far10(top)))
    os.makedirs(OUT, exist_ok=True)
    with open(f'{OUT}/{out_name or "gen_" + fam + ".json"}', 'w') as f:
        json.dump(summary, f, indent=1, default=float)
    print(f'[{fam}] stage B top: {[t["B"]["score"] for t in summary["top"][:5]]}; reference B {ref_b["score"]}; '
          f'runtime {total:.0f}s', flush=True)
    return summary


if __name__ == '__main__':
    # python -I gen.py [back_door|pillar|hatch|all|trim] [--force] [--out NAME] [--corridor-only]
    # trim writes out/gen_trim.json by default; that file is refused if it exists unless --force. --out NAME writes
    # out/NAME instead (use it for diagnostics, e.g. gen_trim_diag_*.json).
    args = sys.argv[1:]
    known = {'--force', '--corridor-only', '--out'}
    for a in args:
        if a.startswith('--') and a not in known:
            sys.exit(f'unknown option {a}; known: {sorted(known)}')
    force = '--force' in args
    corr = '--corridor-only' in args
    out_name = None
    if '--out' in args:
        i = args.index('--out')
        if i + 1 >= len(args) or args[i + 1].startswith('--'):
            sys.exit('--out needs a file name')
        out_name = args[i + 1]
    fams = [a for a in args if not a.startswith('--') and a != out_name] or ['pillar']
    if out_name and len(fams) > 1:
        sys.exit('--out names one file: give one family per run')
    if fams == ['all']:
        fams = ['pillar', 'hatch', 'back_door']
    for f in fams:
        run_family(f, pool_procs=POOL, hull_dir=TRIM_HULL_DIR if f == 'trim' else None, out_name=out_name,
                   corridor_only=corr, force=force)
