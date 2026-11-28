"""Freeze one original-fixture fork with a visually confirmed handoff to loaded walking."""
from pathlib import Path
import json, shutil
root = Path.home()/'.local/share/reel-to-real'
src = root/'onboard-frozen-stock-pilot-am'
dst = root/'onboard-frozen-source-footing-an'
settings=json.loads((src/'sim_kitting/fullstack/onboard-settings.json').read_text())
assert settings['original_d03_receiver'] and not settings['hatch_flange_clearance']
if dst.exists():
    raise SystemExit('Frozen candidate already exists')
shutil.copytree(src,dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dst/'sim_kitting/fullstack'
p=fs/'onboard_hatch_withdrawal.py'
t=p.read_text()
def replace(a,b):
    global t
    assert t.count(a)==1,a
    t=t.replace(a,b)
replace('        self.notes = []','''        self.notes = []
        self.handoff = None
        self.last_gait = np.zeros(3)
        self.leg_original = policy._leg
        self.read_nav_original = policy._read_navigation_pose
        policy._leg = self.leg
        policy._read_navigation_pose = self.read_nav
        self.last_station = None

    def read_nav(self):
        p = self.policy
        self.read_nav_original()
        if self.handoff is None:
            return
        station = p.nav.active_station
        if station != self.last_station:
            # A new rack gives the same stance different map coordinates.
            p.previous_xy = p.pose_estimate[:2].copy()
            p.filtered_v[:] = 0.
            p.velocity_integral[:] = 0.
            self.last_station = station

    def leg(self, requested):
        p = self.policy
        speed = np.asarray(requested).copy()
        if self.in_transition():
            # Preserve the last actual command at grasp inspection/carry entry.
            # SONIC receives a ramp while the seven arm joints fold for transport.
            delta = np.array([.32, .32, .40]) * .02
            speed = self.last_gait + np.clip(speed - self.last_gait, -delta, delta)
        self.last_gait = speed.copy()
        return self.leg_original(speed)

    def in_transition(self):
        p = self.policy
        return (self.handoff is not None and p.phase in ('inspect_load', 'carry')
                and p.clock - self.handoff < 2.5)''')
replace('            return self.original()', '''            if self.in_transition():
                prior = p.targetq[p.arm_a].copy()
                result = self.original()
                # Limit the commanded joint motion while settling the workpiece.
                maximum_step = .020 * np.array([.95,.95,.95,1.05,1.20,1.20,1.20])
                p.targetq[p.arm_a] = prior + np.clip(p.targetq[p.arm_a] - prior,
                                                     -maximum_step, maximum_step)
                return result
            if p.phase not in ('inspect_load','carry'):
                self.handoff = None
            return self.original()''')
replace('        if self.clear and moved > .255 and self.travel >= .27:', '''        measured_clear = self.clear and palm[0] + envelope < MOUTH_X - .025 and moved > .225
        if measured_clear and p.camera_frames:
            part = p._inspect_held()
            if p._is_extracted(part):
                p.deferred_lift = False
                p.seen_lift = p.clock
                p.events.append(dict(t=round(p.clock,3), event='camera_confirmed_grasp_outside_source'))
                self.handoff = p.clock
                self.last_station = p.nav.active_station
                self.notes.append((round(p.clock,3),'measured_withdrawal',round(float(moved),3)))
                p._goto('carry')
                return
        if self.clear and moved > .255 and self.travel >= .27:
            self.handoff = p.clock
            self.last_station = p.nav.active_station''')
p.write_text(t)
audit=fs/'results/onboard-audit.json'
audit.unlink(missing_ok=True)
