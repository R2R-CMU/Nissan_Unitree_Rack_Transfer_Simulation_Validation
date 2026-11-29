"""Limit arm motion as the camera checks the hatch and the gait starts carrying it."""
import numpy as np

class HatchCarryTransition:
    def __init__(self,policy,grip,original):
        self.p,self.grip,self.original=policy,grip,original
        self.velocity=np.zeros(len(policy.arm_a))
        self.last=None
        self.limited_at=-np.inf

    def run(self):
        p=self.p
        before=p.phase
        measured=p.targetq[p.arm_a].copy()
        self.original()
        if not self.grip.enabled() or before not in ('inspect_load','carry'):
            self.last=None
            return
        if self.last is None:
            self.velocity.fill(0.)
            self.last=p.clock-.02
        dt=float(np.clip(p.clock-self.last,.005,.04));self.last=p.clock
        delta=p.targetq[p.arm_a]-measured
        desired=np.clip(delta/dt,-1.,1.)
        # Brake into the target as well as when the IK requests a different branch.
        vmax=np.sqrt(2*6*np.abs(delta));desired=np.clip(desired,-vmax,vmax)
        self.velocity+=np.clip(desired-self.velocity,-6*dt,6*dt)
        next_command=measured+dt*self.velocity
        if np.any(np.abs(next_command-p.targetq[p.arm_a])>.01) and p.clock-self.limited_at>.4:
            self.grip.notes.append((round(p.clock,3),'bounded_handoff',before,round(float(np.max(np.abs(delta))),3)))
            self.limited_at=p.clock
        p.targetq[p.arm_a]=next_command
