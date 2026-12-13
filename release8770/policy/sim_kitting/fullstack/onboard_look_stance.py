"""Close the stance loop using head-to-rack localization and encoded foot motion."""
import numpy as np

def hold_stance(p, top):
    original=p._leg
    class Feedback:
        goal=None
        last=None
        velocity=np.zeros(2); t=None; filtered=None; next_world=None; last_camera=None
        def apply(self,speed):
            if not top.active() or p.phase!='verify_placement':
                return original(speed)
            odom=p.odometry.pos[:2].copy()
            # Anchor pose to an actual registered depth-from-marker measurement,
            # and propagate at the motor rate with odometry between camera fixes.
            if top.last_root is not None and top.last!=self.last_camera:
                self.next_world=top.last_root.copy()
                if self.goal is None:self.goal=self.next_world.copy()
                self.last_camera=top.last
            elif self.next_world is not None and self.last is not None:
                self.next_world += odom-self.last
            self.last=odom
            if self.next_world is None:return original(speed)
            dt=np.clip(p.clock-self.t,.012,.10) if self.t is not None else .02
            self.t=p.clock
            if self.filtered is None:self.filtered=self.next_world.copy()
            delta=.16*(self.next_world-self.filtered);self.filtered+=delta
            self.velocity=.78*self.velocity+.22*delta/dt
            error=self.goal-self.filtered
            corrective=np.clip(4.8*error-1.15*self.velocity,-.65,.65)
            R=p.data.body('pelvis').xmat.reshape(3,3)
            return original(np.r_[np.clip(R[:2,:2].T@corrective,-.48,.48),0.])
    f=Feedback();p._leg=f.apply
