"""Pre-launch tests for the S25 step A chain (23 Dec). Read-only; prints PASS/FAIL lines and exits 1 on any failure.

Environment (no defaults, refuses if missing): STEPA_STATE (settled state npz), STEPA_PATH (path npz), STEPA_CLEAR (clearance
json from the clearance script), STEPA_REC (start check record npz, first record at t = 0), TRIM_ROOT, TRIM_RUN, TRIM_SETTLED,
TRIM_LIB. Usage: stepa_tests.py
"""
import os, sys, json, importlib.util
import numpy as np, mujoco as mj
HERE = os.path.dirname(os.path.abspath(__file__))
for k in ('STEPA_STATE', 'STEPA_PATH', 'STEPA_CLEAR', 'STEPA_REC', 'TRIM_ROOT', 'TRIM_RUN', 'TRIM_SETTLED', 'TRIM_LIB'):
    if not os.environ.get(k): raise SystemExit('refused: %s unset' % k)
sys.path.insert(0, HERE)
import stepa_common as SC
fails = []
def check(name, ok, info=''):
    print('PASS' if ok else 'FAIL', name, info); 
    if not ok: fails.append(name)
ST = SC.load_state()
# (1) path row 0 equals the state (joints 1e-6 rad; base and part from the state, 1e-6 m)
sys.argv = ['x', 'none', '/dev/null']
spec = importlib.util.spec_from_file_location('G', os.path.join(HERE, 'part3_regrip_closing.py')); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
P = G.P; M, D = P.M, P.D
PA = np.load(os.environ['STEPA_PATH'], allow_pickle=True)
names = [str(n) for n in PA['joint_names']]; row0 = np.asarray(PA['q'])[0]
dj = max(abs(row0[i] - ST['qpos'][P.JQ[n]]) for i, n in enumerate(names))
check('path row 0 = state joints (1e-6 rad)', dj <= 1e-6, 'max %.2e rad' % dj)
pa = M.jnt_qposadr[M.body('part_S25').jntadr[0]]
check('state part pose present and finite', np.all(np.isfinite(ST['qpos'][pa:pa + 7])), 'part pos %s' % np.round(ST['qpos'][pa:pa + 3], 5).tolist())
REC = np.load(os.environ['STEPA_REC'], allow_pickle=True)
dq = np.max(np.abs(REC['qpos'][0][:7] - ST['qpos'][:7]))
check('first record base = state base (1e-6)', dq <= 1e-6, 'max %.2e' % dq)
check('first record part = state part (1e-6 m)', np.max(np.abs(REC['part_pos'][0] - ST['qpos'][pa:pa + 3])) <= 1e-6)
# (2) clearance at row 0 (table) versus a plain mj_geomDistance on the saved state
D.qpos[:] = ST['qpos']; mj.mj_forward(M, D)
fg = [g for g in range(M.ngeom) if P.body_name(g).startswith('right_hand_') and M.geom_contype[g] != 0]
pg = [g for g in range(M.ngeom) if P.body_name(g) == 'part_S25' and M.geom_contype[g] != 0]
ft = np.zeros(6); dmin = 0.05
for a in fg:
    for b in pg: dmin = min(dmin, mj.mj_geomDistance(M, D, a, b, 0.05, ft))
tab = json.load(open(os.environ['STEPA_CLEAR']))
check('clearance row 0 finger-part = plain mj_geomDistance on the state (0.05 mm)', abs(tab[0]['finger_part_mm'] - round(dmin * 1e3, 2)) <= 0.05,
      'table %.2f mm, plain %.2f mm' % (tab[0]['finger_part_mm'], dmin * 1e3))
# (3) first record: vertical foot forces between 320 and 350 N
f0 = float(REC['fz'][0].sum())
check('first record foot force sum in 320-350 N', 320 <= f0 <= 350, '%.1f N' % f0)
# (4) each criterion can pass and fail on recordings
rec = {k: np.asarray(REC[k]) for k in REC.files if REC[k].ndim > 0 and len(REC[k]) == len(REC['t'])}
base_ok = SC.criteria(dict(rec, slip_win_mm=np.zeros(len(rec['t'])), slip_win_deg=np.zeros(len(rec['t']))), t_close=1.0, t_open=2.0)
def bad(res): return [k for k, v in res.items() if not v[2]]
check('recording passes the start criteria (no opening in a start record: L16 drag not applied)', not bad({k: v for k, v in base_ok.items() if k not in ('L14_slip_mm', 'L14_slip_deg', 'L16_part_drag_max_mm', 'L16_part_turn_max_deg')}), str(bad(base_ok)))
old = np.load(os.path.join(os.path.dirname(os.environ['STEPA_REC']), 'start_check4.npz'), allow_pickle=True) if os.path.exists(os.path.join(os.path.dirname(os.environ['STEPA_REC']), 'start_check4.npz')) else None
if old is not None:
    ro = {k: np.asarray(old[k]) for k in old.files if old[k].ndim > 0 and len(old[k]) == len(old['t'])}
    ro['slip_win_mm'] = np.zeros(len(ro['t'])); ro['slip_win_deg'] = np.zeros(len(ro['t']))
    r_old = SC.criteria(ro)
    check('L9 pelvis criterion fails on the old recording (3.18 mm at 0.2 s)', not r_old['L9_body_pelvis_mm'][2], '%.2f mm' % r_old['L9_body_pelvis_mm'][0])
d2 = dict(rec); d2['foot_move_mm'] = np.asarray(rec['foot_move_mm']).copy(); d2['foot_move_mm'][5:, 0] = 5.0
check('feet criterion fails when a foot moves 5 mm (synthetic on recording)', not SC.criteria(dict(d2, slip_win_mm=np.zeros(len(rec['t'])), slip_win_deg=np.zeros(len(rec['t']))))['feet_move_mm'][2])
n = len(rec['t']); tt = rec['t']
w_ok = dict(rec, slip_win_mm=np.full(n, 1.0), slip_win_deg=np.full(n, 0.5))
w_bad = dict(rec, slip_win_mm=np.where(tt >= 1.0, 6.0, 1.0), slip_win_deg=np.full(n, 0.5))
r1 = SC.criteria(w_ok, t_close=0.5, t_open=2.5); r2 = SC.criteria(w_bad, t_close=0.5, t_open=2.5)
check('L14 slip passes (1 mm) on synthetic closed window', r1['L14_slip_mm'][2], '%.1f mm' % r1['L14_slip_mm'][0])
check('L14 slip fails (6 mm) on synthetic closed window', not r2['L14_slip_mm'][2], '%.1f mm' % r2['L14_slip_mm'][0])
# (5) path JSON names the state it was built from
pj = json.load(open(os.environ['STEPA_PATH'].replace('.npz', '.json')))
check('path built from this state (sha256 in path JSON)', pj.get('state_sha256') == SC.sha256(os.environ['STEPA_STATE']))
# (6) window criteria fail on synthetic changes of the recording (full-run timeline, 16.5 s)
T_P0 = 1.5; TE = T_P0 + 12.0 + 3.0; tt = np.arange(0, TE + 1e-9, 0.01); nn = len(tt)
pp = np.tile(ST['qpos'][pa:pa + 3], (nn, 1)); pq = np.tile(ST['qpos'][pa + 3:pa + 7], (nn, 1))
base = dict(t=tt, pel_err_mm=np.zeros((nn, 3)), att_err_deg=np.zeros((nn, 3)), robot_rack_N=np.zeros(nn), robot_self=np.zeros(nn),
            robot_other=np.zeros(nn), part_other=np.zeros(nn), foot_move_mm=np.zeros((nn, 2)), fz=np.full((nn, 2), 170.0),
            edge_mm=np.full((nn, 2), 20.0), part_pos=pp, part_quat=pq, slip_win_mm=np.zeros(nn), slip_win_deg=np.zeros(nn))
def run(o): return SC.criteria(o, t_close=T_P0 + 2.0, t_open=T_P0 + 7.0, t_pull0=T_P0 + 2.0, t_pull1=T_P0 + 6.0, t_end=TE)
_pull = np.where(tt >= T_P0 + 6.0, -0.09, np.where(tt >= T_P0 + 2.0, -0.09 * (tt - T_P0 - 2.0) / 4.0, 0.0))
base['part_pos'] = pp + np.stack([_pull, np.zeros(nn), np.zeros(nn)], axis=1)
g = run(base); check('synthetic clean run passes every window criterion', all(v[2] for v in g.values()), str([k for k, v in g.items() if not v[2]]))
sh = dict(base); sh['part_pos'] = base['part_pos'].copy()
check('L12 travel passes at 90 mm', run(sh)['L12_part_travel_mm'][2])
sh2 = dict(base); q = base['part_pos'].copy(); q[tt >= T_P0 + 6.0, 0] += 0.04; sh2['part_pos'] = q
check('L12 travel fails at 50 mm', not run(sh2)['L12_part_travel_mm'][2])
sh3 = dict(base); q = base['part_pos'].copy(); q[(tt >= T_P0 + 9.0) & (tt < T_P0 + 10.5), 0] -= 0.006; sh3['part_pos'] = q
check('L16 drag fails on a 6 mm drag and return during back-out', not run(sh3)['L16_part_drag_max_mm'][2])
sh4 = dict(base); q = base['part_pos'].copy(); q[tt >= TE - 0.5, 1] += 0.003; sh4['part_pos'] = q
check('L11 rest fails at 3 mm in the last second', not run(sh4)['L11_part_last_1s_mm'][2])
sh6 = dict(base); q = base['part_pos'].copy(); q[(tt >= T_P0 + 11.0) & (tt < T_P0 + 11.5), 2] += 0.02; sh6['part_pos'] = q
check('L16 fails on a 20 mm lift and return at 12.5 s', not run(sh6)['L16_part_drag_max_mm'][2])
sh5 = dict(base); ro = np.zeros(nn); ro[50] = 1; sh5['robot_other'] = ro
check('L15 robot-other fails on one contact', not run(sh5)['L15_robot_other_count'][2])
# (7) torque gate: closing direction passes, opening direction (all digits or one digit) fails
T_GATE = [1.0, 0.35, 0.48, 0.24]; S_GATE = [-1, -1, 1, 1]
check('torque gate passes torques in the closing direction', SC.gate_pass(SC.gate_ratio([-0.88, -0.42, 0.62, 0.27], S_GATE, T_GATE)))
check('torque gate fails torques in the opening direction (all digits)', not SC.gate_pass(SC.gate_ratio([0.88, 0.42, -0.62, -0.27], S_GATE, T_GATE)))
check('torque gate fails when one digit pushes in the opening direction', not SC.gate_pass(SC.gate_ratio([-0.88, -0.42, -0.62, 0.27], S_GATE, T_GATE)))
# (8) short-test penetration limit: passes at 2.0 mm, fails at 3.0 mm (synthetic on the v2 window)
_pm = np.zeros(nn); _pm[tt > T_P0 + 2.0] = 2.0
check('short test: penetration 2.0 mm passes', SC.criteria_short(dict(base, pen_mm=_pm, slip_win_mm=np.zeros(nn), slip_win_deg=np.zeros(nn), wq=np.tile([1.0, 0, 0, 0], (nn, 1)), pw=np.zeros((nn, 3))), T_P0, TE)['L_penetration_max_mm'][2])
_pm[tt > T_P0 + 2.0] = 3.0
check('short test: penetration 3.0 mm fails', not SC.criteria_short(dict(base, pen_mm=_pm, slip_win_mm=np.zeros(nn), slip_win_deg=np.zeros(nn), wq=np.tile([1.0, 0, 0, 0], (nn, 1)), pw=np.zeros((nn, 3))), T_P0, TE)['L_penetration_max_mm'][2])
# (9) path checker (23 Dec): start check 2 mm; closing hand track 0.5 mm and 0.15 deg (hand space). Planted: 1 mm drift refused.
def _refused(f):
    try:
        f(); return False
    except SystemExit:
        return True
check('start check passes 1 mm', not _refused(lambda: SC.check_start(1.0)))
check('start check refuses 3 mm (planted)', _refused(lambda: SC.check_start(3.0)))
check('hand track passes zero drift (passed run against itself)', not _refused(lambda: SC.check_hand_track(np.zeros(100), np.zeros(100))))
check('hand track refuses 1 mm drift during closing (planted)', _refused(lambda: SC.check_hand_track(np.full(100, 1.0), np.zeros(100))))
check('hand track refuses 0.3 deg rotation drift (planted)', _refused(lambda: SC.check_hand_track(np.zeros(100), np.full(100, 0.3))))
print('ALL PASS' if not fails else 'FAILED: %s' % fails)
sys.exit(1 if fails else 0)
