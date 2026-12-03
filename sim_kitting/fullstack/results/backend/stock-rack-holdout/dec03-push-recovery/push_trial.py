"""Disclosed development pilot: a sideways push on the pelvis during the carry, to provoke the drift seen in walk-offs.
The push is an environment disturbance applied by the simulator (MuJoCo Warp xfrc_applied on the device), never visible to the controller
except through its own sensors. Usage (inside a cohort tree):
  PYTHONPATH=<tree> python push_trial.py <run_dir> --profile P --seed S --source K --cohort C --push-newton F [--push-phase carry --push-at 1.0 --push-seconds 0.25]
"""
import sys, json, argparse
import numpy as np
from sim_kitting.fullstack import factory_cycle, onboard_trials

ap = argparse.ArgumentParser(add_help=False)
ap.add_argument('--push-newton', type=float, required=True)
ap.add_argument('--push-phase', default='carry')
ap.add_argument('--push-at', type=float, default=1.0)
ap.add_argument('--push-seconds', type=float, default=.25)
push, rest = ap.parse_known_args()
log = []
inner = factory_cycle.factory_engine

def factory_engine(job):
    engine = inner(job)
    cycle = engine.control_cycle
    pelvis = job.model.body('pelvis').id
    dev = engine.data.xfrc_applied            # device copy read by the captured physics graph; host copy stays zero
    import warp as wp
    def set_force(vec):
        f = np.zeros((1, job.model.nbody, 6), np.float32); f[0, pelvis, :3] = vec
        with wp.ScopedDevice(engine.device): dev.assign(f)
    state = dict(done=False, on=False, start=None)
    def control_cycle(j):
        d = j.data
        active = (not state['done'] and j.phase == push.push_phase and j.stage_age >= push.push_at)
        if active and state['start'] is None:
            state['start'] = float(d.time)
        if state['start'] is not None and not state['done']:
            if float(d.time) - state['start'] < push.push_seconds:
                lateral = d.xmat[pelvis].reshape(3, 3)[:, 1]          # pelvis +y axis in world
                set_force(push.push_newton * lateral)
                if not state['on']:
                    log.append(dict(t=round(float(d.time), 3), event='push_start', newton=push.push_newton,
                                    direction=[round(float(v), 3) for v in lateral], order=int(j.order_index)))
                    state['on'] = True
            else:
                set_force(np.zeros(3))
                state['done'] = True
                log.append(dict(t=round(float(d.time), 3), event='push_end'))
        return cycle(j)
    engine.control_cycle = control_cycle
    return engine

factory_cycle.factory_engine = factory_engine
sys.argv = [sys.argv[0]] + rest
onboard_trials.main()
from pathlib import Path
Path(rest[0], 'push.json').write_text(json.dumps(dict(push=vars(push), log=log)))
