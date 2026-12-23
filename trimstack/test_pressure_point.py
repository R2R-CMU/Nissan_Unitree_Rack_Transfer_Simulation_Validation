"""Pressure point estimator and edge trigger (S0-15 point 1). Evaluation data (case 2-r2) comes from env CASE2_NPZ; the model is
the policy model approach.xml under TRIM_ROOT. Run: python -B -I trimstack/test_pressure_point.py"""
import os, sys
import numpy as np
import mujoco

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from trimstack import pressure_point as PP  # noqa: E402

_SKIPS = []


def _skip(*a):
    """A skipped test prints SKIP (never PASS) and is recorded so the main loop does not count it."""
    _SKIPS.append(a); print(*a)


def _policy_model():
    root = os.environ.get('TRIM_ROOT')
    assert root, 'TRIM_ROOT is needed'
    return mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))


def test_trigger_freezes_then_stops_on_sustained_edge_contact():
    tr = PP.EdgeTrigger()
    feet = [dict(margin=0.001), dict(margin=0.02)]
    t = 0.0
    seq = []
    while t < 0.6:
        seq.append(tr.update(t, feet)); t += 0.001
    assert 'freeze' in seq and seq.index('freeze') == 30, seq.index('freeze')
    assert tr.stop and seq[-1] == 'stop', seq[-1]
    tr2 = PP.EdgeTrigger()
    ok = [tr2.update(0.001 * k, [dict(margin=0.02)]) for k in range(500)]
    assert set(ok) == {'ok'}


def test_trigger_not_on_brief_contact():
    tr = PP.EdgeTrigger()
    s = []
    for k in range(100):
        m = 0.001 if k < 20 else 0.02             # 20 ms below the margin, then clear
        s.append(tr.update(0.001 * k, [dict(margin=m)]))
    assert 'freeze' not in s and tr.frozen_at is None


def test_estimator_on_case2_recorded_state_meets_three_mm_standing():
    npz = os.environ.get('CASE2_NPZ')
    if not npz or not os.path.exists(npz):
        raise AssertionError('CASE2_NPZ is needed (case2r2_split.npz)')
    m = _policy_model()
    est = PP.PressureEstimator(m)
    z = np.load(npz, allow_pickle=True)
    qpos, tau, cop, fz = z['qpos'], z['tau'], z['cop_world'], z['fz']
    errs = {0: [], 1: []}
    fzerr = {}
    for i in range(0, len(qpos), 5):
        out = est.estimate(qpos[i, 7:50], qpos[i, 3:7], tau[min(i, len(tau) - 1)])
        for f in (0, 1):
            if fz[i, f] < 50:
                continue
            # truth in the same foot frame, relative to the ankle origin
            from scipy.spatial.transform import Rotation as Rot  # noqa
            d = est.d
            d.qpos[:50] = qpos[i, :50]                       # the record's full pose (pelvis position too) for the truth frame
            d.qvel[:] = 0.0
            mujoco.mj_kinematics(est.m, d)
            R = d.xmat[est.bid[f]].reshape(3, 3); o = d.xpos[est.bid[f]]
            p_true = R.T @ (np.array([cop[i, f, 0], cop[i, f, 1], 0.0]) - o)
            errs[f].append(np.hypot(out[f]['px'] - p_true[0], out[f]['py'] - p_true[1]))
            fzerr.setdefault(f, []).append(abs(out[f]['Fz'] - fz[i, f]) / fz[i, f])
    for f in (0, 1):
        e = np.array(errs[f])
        fe = np.array(fzerr[f])
        print('case2 foot', f, 'Fz rel err median', round(float(np.median(fe)), 4), '95%', round(float(np.percentile(fe, 95)), 4))
        assert np.median(fe) < 0.02, ('load', f, np.median(fe))
        assert np.median(e) < 0.001 and np.percentile(e, 95) < 0.003, (f, np.median(e), np.percentile(e, 95))
        print('case2 foot', f, 'median mm', round(1e3 * float(np.median(e)), 2), '95% mm', round(1e3 * float(np.percentile(e, 95)), 2))



def _trigger_on_run(run_dir, t0, t1, est):
    """Replays the monitor's pressure trigger on a recorded run: bus joints and applied commands (1 kHz), IMU attitude from the
    trajectory truth (25 Hz, nearest). Evaluates every 5 ms like insert_cont (PP_EVAL_S). Returns (first freeze time, first stop)."""
    zb = np.load(os.path.join(run_dir, 'bus.npz')); S, C = zb['sensors'], zb['ctrl']
    zt = np.load(os.path.join(run_dir, 'trajectory.npz'), allow_pickle=True); tq, qp = zt['time'], zt['qpos']
    tr = PP.EdgeTrigger(); fz = None; fs = None
    for k in range(int(round(t0 / 0.001)), min(int(round(t1 / 0.001)), len(S)), 5):
        t = k * 0.001
        j = int(np.argmin(np.abs(tq - t)))
        tau = np.zeros(43); tau[:12] = C[k][:12]
        feet = est.estimate(S[k, :43], qp[j, 3:7], tau)
        st = tr.update(t, feet)
        if st == 'freeze' and fz is None:
            fz = t
        if st == 'stop' and fs is None:
            fs = t
    return fz, fs


def test_pressure_trigger_on_recorded_runs_run2_fires_before_1p9_s_run1_never():
    root = os.environ.get('TRIM_ROOT'); r1 = os.environ.get('RUN1_STORE_DIR'); r2 = os.environ.get('RUN2_STORE_DIR')
    assert root and r1 and r2, 'TRIM_ROOT, RUN1_STORE_DIR and RUN2_STORE_DIR are needed'
    est = PP.PressureEstimator(_policy_model())
    fz2, _ = _trigger_on_run(os.path.join(r2, 'transit-s7-insert-move-r2'), 35.0, 38.2, est)
    assert fz2 is not None and fz2 - 35.0 < 1.9, ('run 2 freeze after the switch (s)', fz2)
    fz1, fs1 = _trigger_on_run(os.path.join(r1, 'transit-s7-insert-hold-r1'), 27.6, 49.5, est)
    assert fz1 is None and fs1 is None, ('run 1 must not trigger', fz1, fs1)
    print('run 2 freeze at', round(fz2, 3), 's (switch 35.0 s); run 1 no trigger')

def test_edge_trigger_accumulates_after_freeze_and_counts_unloaded_feet():
    """N2: after the freeze, low samples accumulate (a clear sample does not restart the 0.3 s); N3: both feet unloaded is below."""
    from trimstack import pressure_point as PP
    tr = PP.EdgeTrigger()
    low = [dict(margin=0.001), dict(margin=0.2)]
    clear = [dict(margin=0.05), dict(margin=0.2)]
    t = 0.0; out = []
    while t < 0.05:
        out.append(tr.update(round(t, 3), low)); t += 0.005
    assert 'freeze' in out, out
    stop_seen = False
    for k in range(2000):                                  # 0.3 s of low time at one low sample per 100 ms takes about 6 s
        t += 0.005
        ev = tr.update(round(t, 3), low if k % 20 == 0 else clear)
        if ev == 'stop':
            stop_seen = True; break
    assert stop_seen, 'alternating low and clear samples must still stop after 0.3 s accumulated'
    tr2 = PP.EdgeTrigger(); none = [dict(margin=float('nan')), dict(margin=float('nan'))]
    ev = [tr2.update(round(0.005 * k, 3), none) for k in range(8)]
    assert 'freeze' in ev, ev                                          # both feet unloaded: below, freezes after 30 ms
    print('PASS checks: accumulation after the freeze and unloaded feet count as below')


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            n0 = len(_SKIPS); fn()
            if len(_SKIPS) == n0:
                print('PASS', name)
