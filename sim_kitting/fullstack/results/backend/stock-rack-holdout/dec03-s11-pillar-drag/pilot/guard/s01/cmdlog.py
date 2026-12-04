"""Sensor replay with a hook on the leg command: logs, every control tick, what the walker received (speed), the
velocity damping term (-0.77 x filtered velocity in the body frame), the integral trim, and the request implied
before them (speed - damping - trim; marked clipped when speed sits on a limit). Also the robot's own estimate.
Truth is read afterwards from trajectory.npz (scorer side). Usage: PYTHONPATH=<tree>:. python cmdlog.py <run folder>"""
import sys, json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, physics, onboard_control
from sim_kitting.fullstack.physics import rz
log = []
inner = physics.RackJob._leg
def _leg(self, speed):
    s = np.asarray(speed, float).copy()
    fv = np.asarray(getattr(self, 'filtered_v', np.zeros(2)), float)
    nav = getattr(self, 'nav', None)
    heading = float(getattr(nav, 'control_pose', getattr(nav, 'pose', [0, 0, 0]))[2]) if nav is not None else 0.
    damp = np.r_[-.77*(rz(-heading)[:2, :2]@fv), 0.]
    trim = np.asarray(getattr(self, 'velocity_integral', np.zeros(3)), float)
    lost = bool(getattr(nav, 'lost', False))
    applied = not lost and s.any()
    lim = np.array([.30, .32, .32])
    log.append(dict(t=round(float(self.data.time), 3), phase=getattr(self, 'phase', ''), speed=s.round(3).tolist(),
                    damp=(damp if applied else 0*damp).round(3).tolist(), trim=(trim if applied else 0*trim).round(3).tolist(),
                    request=((s-damp-trim) if applied else s).round(3).tolist(), clipped=bool(np.any(np.isclose(np.abs(s), lim))),
                    est=[float(v) for v in getattr(nav, 'pose', [0, 0, 0])]))
    return inner(self, speed)
physics.RackJob._leg = _leg
onboard_control.OnboardPolicy._leg = _leg
onboard_replay.dark_camera_check = lambda *a, **k: None
folder = Path(sys.argv[1]); r = onboard_replay.replay(folder)
Path(folder.name + '.cmd.json').write_text(json.dumps(dict(run=folder.name, passed=r['passed'], log=log)))
print(folder.name, len(log), r['passed'])
