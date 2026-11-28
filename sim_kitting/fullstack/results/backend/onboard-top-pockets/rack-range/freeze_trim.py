from pathlib import Path
import shutil,json
s=Path.home()/'.local/share/reel-to-real/onboard-frozen-rack-servo-ah';d=s.with_name('onboard-frozen-rack-trim-bb')
assert not d.exists()
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=d/'sim_kitting/fullstack'
def rep(path,old,new):
 t=path.read_text();assert t.count(old)==1;path.write_text(t.replace(old,new))
p=fs/'onboard_range_servo.py'
rep(p, '            self.range_speed=np.zeros(3)', '            self.range_speed=np.zeros(3)\n            self.dock_trim=np.zeros(2)\n            self.trim_time=self.clock')
rep(p,"            world_cmd=np.clip(desired+.65*(desired-self.range_velocity),[-.24,-.18],[.26,.18])","""            # A loaded G1 can stand still even under a small nonzero gait request.
            # Integrate only fresh, measured position error during forward approach;
            # freeze or unwind at the actuator limits. The reverse-motion stop is separate.
            dt=np.clip(self.clock-self.trim_time,0.,.05)
            self.trim_time=self.clock
            if self.phase=='insert' and self.clock-self.range_fix<.25:
                self.dock_trim=np.clip(self.dock_trim+np.array([1.45,.9])*err*dt,
                                       [-.06,-.09],[.21,.09])
            else:
                self.dock_trim*=max(0.,1.-3.*dt)
            world_cmd=np.clip(desired+.65*(desired-self.range_velocity)+self.dock_trim,
                              [-.22,-.24],[.46,.24])""")
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
