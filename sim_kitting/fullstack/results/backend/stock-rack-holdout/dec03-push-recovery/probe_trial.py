"""Diagnosis run (disclosed, not a policy): one second into the carry, replace the leg command for --seconds with a
fixed (forward, sideways, turn) request, then return control to the unchanged controller. Reproduces the command
pattern seen at the start of both pushed runaways (gh-107, gm-108: backward + sideways + full turn at once).
Usage: probe_trial.py <run_dir> --profile ... --seed S --source K --cohort C --probe -0.2 -0.29 0.23 [--seconds 1.5]"""
import sys, json, argparse
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import physics, onboard_control, onboard_trials
ap = argparse.ArgumentParser(add_help=False)
ap.add_argument('--probe', type=float, nargs=3, required=True)
ap.add_argument('--seconds', type=float, default=1.5)
ap.add_argument('--at', type=float, default=1.0)
pr, rest = ap.parse_known_args()
log = []; state = dict(start=None, done=False)
inner = physics.RackJob._leg
def _leg(self, speed):
    if not state['done'] and getattr(self, 'phase', '') == 'carry' and self.stage_age >= pr.at:
        t = float(self.data.time)
        if state['start'] is None:
            state['start'] = t; log.append(dict(t=round(t, 3), event='probe_start', probe=pr.probe))
        if t - state['start'] < pr.seconds:
            return inner(self, np.array(pr.probe, float))
        state['done'] = True; log.append(dict(t=round(t, 3), event='probe_end'))
    return inner(self, speed)
physics.RackJob._leg = _leg
onboard_control.OnboardPolicy._leg = _leg
sys.argv = [sys.argv[0]] + rest
try:
    onboard_trials.main()
finally:
    Path(rest[0]).mkdir(parents=True, exist_ok=True)
    Path(rest[0], 'probe.json').write_text(json.dumps(dict(probe=vars(pr), log=log)))
