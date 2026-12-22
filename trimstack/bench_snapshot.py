"""Evaluator-only snapshot of the simulator and of the Bench's own control state (default off).

Enable with TRIM_SNAPSHOT_AT=<seconds> and TRIM_SNAPSHOT_PATH=<file.npz>. The Bench run loop calls maybe_write() once per
tick; the snapshot is written the first time the simulator time reaches TRIM_SNAPSHOT_AT. Nothing is read or changed in the
run; restore() is called only by an explicit script.

Stored: the full integration state from mj_getState (time, qpos, qvel, act, ctrl, qacc_warmstart, plugin, mocap, userdata)
and the Bench attributes below that are plain numbers or arrays.
Not stored (cannot be reconstructed from the file): the planted-base estimator (planted), the stand IMU and leg controller
(stand, the SONIC leg policy and its history), base_comp internal filters, guard buffers, the replan and SONIC reference
(ref, live_ref) history, the diagnostic and record dicts (rec, rack_log, tilt_trace, gate), and the planner (static, must
be rebuilt from the same inputs). A restored run therefore matches the source only for the pieces above that are stored.
"""
import json, os
import numpy as np
import mujoco as mj

_STATE_SPEC = mj.mjtState.mjSTATE_INTEGRATION
_ATTRS = ('off', 'last_cmd', 'last_off', 'last_ff', 'last_grip', 'grip_off', 'comp_applied', 'left_vec', 'last_left',
          'corr_on', 'comp_on', 'comp_t0', 'comp_off_t', 'limp_seen', 'limp_t0', 'replan_stopped', 'pin_base', 'pin_pose',
          'base', 'freeze_stop', 'shift', 'left_t0')
_done = {'written': False}


def _attr_dump(bench):
    out = {}
    for name in _ATTRS:
        v = getattr(bench, name, None)
        if v is None:
            out[name] = None
        elif isinstance(v, np.ndarray):
            out[name] = dict(array=v.tolist())
        elif isinstance(v, (bool, int, float, str)):
            out[name] = v
        elif isinstance(v, (list, tuple)) and all(isinstance(x, (int, float)) for x in v):
            out[name] = dict(array=list(v))
        else:
            out[name] = dict(unstored=type(v).__name__)
    return out


def write(m, d, path, bench=None):
    st = np.zeros(mj.mj_stateSize(m, _STATE_SPEC))
    mj.mj_getState(m, d, st, _STATE_SPEC)
    meta = dict(time=float(d.time), spec='mjSTATE_INTEGRATION', nstate=int(st.size),
                attrs=_attr_dump(bench) if bench is not None else None,
                not_stored=['planted', 'stand', 'base_comp', 'guard', 'diag', 'rec', 'rack_log', 'tilt_trace', 'gate',
                            'ref', 'live_ref', 'planner', 'segment position (stage, i_tick, seconds, angles, ff: locals of run())',
                            'derived data (xpos, cvel) are one step old at the source tick; restore runs mj_forward'])
    np.savez(path, state=st, meta=np.frombuffer(json.dumps(meta).encode(), dtype=np.uint8))
    return meta


def read(m, d, path):
    z = np.load(path)
    meta = json.loads(bytes(z['meta']).decode())
    st = np.asarray(z['state'], float)
    mj.mj_setState(m, d, st, _STATE_SPEC)
    mj.mj_forward(m, d)
    return meta


def maybe_write(bench):
    """Hook for Bench.run: writes once when the simulator time reaches TRIM_SNAPSHOT_AT. Default off (env unset)."""
    at = os.environ.get('TRIM_SNAPSHOT_AT')
    if at is None or _done['written']:
        return None
    try:
        at_s = float(at)
    except ValueError:
        raise SystemExit('TRIM_SNAPSHOT_AT must be a number of seconds, got %r' % at)
    if float(bench.d.time) + 1e-9 < at_s:
        return None
    path = os.environ.get('TRIM_SNAPSHOT_PATH', 'bench_snapshot.npz')
    _done['written'] = True          # one attempt per process, also when the write fails
    try:
        return write(bench.m, bench.d, path, bench)
    except OSError as e:
        print('bench snapshot not written: %s' % e, flush=True)
        return None


def restore_into_bench(bench, path):
    """Load a snapshot into a constructed Bench: simulator state (mj_setState) and the stored attributes. The Bench is then
    stepped by its own run(); the finger law and filters are the Bench's own. Not stored pieces (see module docstring) keep
    their construction values, so continuation matches the source only up to those pieces."""
    meta = read(bench.m, bench.d, path)
    for name, v in (meta.get('attrs') or {}).items():
        if isinstance(v, dict) and 'array' in v:
            setattr(bench, name, np.asarray(v['array'], float) if name not in ('base',) else np.asarray(v['array'], float))
        elif isinstance(v, dict):
            continue
        elif v is not None:
            setattr(bench, name, v)
    return meta
