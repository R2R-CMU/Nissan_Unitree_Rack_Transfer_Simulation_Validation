"""S13 source approach. SONIC to torque stance under a marker-free head camera.

Only the gyro, independent joint readings and depth samples cross into this
controller. The robot is initially level, near the outer edge of the first
rack and facing the front. This is a bounded local approach without SLAM.
"""
from pathlib import Path
from types import SimpleNamespace
import mujoco as mj
import numpy as np
from .motion import _Arm, Unreachable, observe_qpos
from .unloaded import _model, _joint_set, sonic, SonicRackLocomotion
from .unloaded_dock import rack_front


def start_qpos(root, x=-1.45, y=1.2725, yaw=0.):
    """Simulator initialization only. Never apply after the first physics step."""
    m = _model(Path(root))
    q = m.qpos0.copy()
    q[:7] = [x,y,.765,np.cos(yaw/2),0.,0.,np.sin(yaw/2)]
    q[[m.joint(n).qposadr[0] for n in sonic.NAMES]] = sonic.HOME
    return q


class Approach:
    brake_lead=.065
    # Opt-in closed-loop re-approach (default off, so the pick path and DestApproach are unchanged).
    # Before the observation transition, a stance that is inside the corridor but outside
    # retry_entry_tol is re-approached: walk forward again, brake at the goal, settle, re-check.
    max_retries=0
    phase_brake=False    # development (NAV_DEV_PHASE_BRAKE); set by the mission
    retry_entry_tol=.04
    retry_brake_lead=0.
    retry_budget_s=3.0
    retry_min_speed=.20

    noise_spec = None      # policy-side nominal noise spec for plane bands (None = legacy fixed bands)

    def __init__(self, root, slot, weights):
        if slot != 'S13':
            raise ValueError('Outer-edge localization qualified only for S13')
        self.slot = slot
        self.root = Path(root)
        self.goal = observe_qpos(self.root,slot)
        self.m = _model(self.root)
        self.d = mj.MjData(self.m)
        self.d.qpos[:7] = [0.,0.,0.,1.,0.,0.,0.]
        self.arm = _Arm(self.root)
        self.qa, self.va, self.limits = _joint_set(self.m)
        limbs = np.array([self.m.actuator(n).id for n in sonic.NAMES])
        job = SimpleNamespace(model=self.m,data=self.d,targetq=np.zeros(43),
                              kp=np.zeros(43),kd=np.zeros(43),leg_a=limbs[:12])
        job.targetq[limbs] = sonic.HOME
        self.network = SonicRackLocomotion(job,weights)
        for i in range(12,43):
            n = self.m.actuator(i).name
            if '_hand_' in n:
                job.kp[i],job.kd[i] = 4.2,.052
            elif 'wrist' in n:
                job.kp[i],job.kd[i] = 140,3.5
            elif 'waist' in n:
                job.kp[i],job.kd[i] = 420,13
            else:
                job.kp[i],job.kd[i] = 330,9
        self.job=job
        edge=self.m.geom('source_post1_0')
        self.edge_y=edge.pos[1]+edge.size[1]
        self.range=1.45
        self.bias=0.
        self.y=self.goal[1]
        self.last_seen=-10.
        self.halt=None
        self.stage='SONIC stand'
        self.t=0.
        self.nom=None
        self.imu=np.array([1.,0.,0.,0.])
        self.ready=False
        self.ready_estimate=None   # record only: first accepted stance estimate (no control use)
        self.reason=''
        self.info={'phase':self.stage,'sensor':'Head depth, gyro and encoders'}
        self.ramp=None
        self.initial_torque=None
        self.stable=0
        self.last_twist=np.zeros(3)
        self.retries=0
        self.active_brake=self.brake_lead
        self.walk_deadline=5.6

    def _estimated_pose(self):
        q = self.d.qpos.copy()
        dq = np.array([np.cos(self.bias/2),0.,0.,np.sin(self.bias/2)])
        mj.mju_mulQuat(q[3:7],dq,q[3:7].copy())
        q[:2]=[-self.range,self.y]
        # At rest use the lowest sole sphere as a zero-height reference.
        m,d=self.arm.m,self.arm.d
        d.qpos[:]=q
        mj.mj_kinematics(m,d)
        mj.mj_camlight(m,d)
        mj.mj_forward(m,d)
        soles=np.isin(m.geom_bodyid,self.arm.feet)&(m.geom_type==mj.mjtGeom.mjGEOM_SPHERE)
        q[2]=-np.min(d.geom_xpos[soles,2]-m.geom_size[soles,0])
        return q

    # --- development (NAV_DEV_PHASE_BRAKE): gait-phase-aware brake -----------------------------------------
    # Inputs: encoder joints and the IMU-integrated attitude in the controller's own model, plus the visual range. Never
    # contact data. Dev gait logs (FINDINGS, 17 Dec): a brake early in double support settles at the feet midpoint; a brake
    # late in the step lets the trailing foot complete its step (+0.08..+0.14 m).
    PB_TD_GAP = .02       # swing foot this much above the stance foot counts as airborne (m)
    PB_TD_LAND = .008     # back within this of the stance foot height counts as a touchdown (m)
    PB_SHORT = -.07       # predicted settle (feet midpoint, goal frame) below this: defer the brake (v4: was -.065; the v3 6 mm lift check was removed: it fired on the slow heel rise of dev seed 3389)
    PB_LATE_S = .45       # brake once this long after the last touchdown, or at the next lift-off if earlier
    PB_CAP = .02          # never defer past an estimated pelvis position this far beyond the goal (m)

    def _gait_track(self, obs):
        if getattr(self, '_pb_kin', None) is None:
            self._pb_kin = mj.MjData(self.m)
            self._pb_feet = [self.m.body(n + '_ankle_roll_link').id for n in ('left', 'right')]
            self._pb_air = [False, False]
            self._pb_td = None
            self.pb_log = []
        k = self._pb_kin
        k.qpos[:] = 0.
        k.qpos[3:7] = self.d.qpos[3:7]
        k.qpos[7:] = obs.joints
        mj.mj_kinematics(self.m, k)
        f = k.xpos[self._pb_feet]
        z = f[:, 2]
        for j in (0, 1):
            if z[j] > z[1 - j] + self.PB_TD_GAP:
                self._pb_air[j] = True
            elif self._pb_air[j] and z[j] < z[1 - j] + self.PB_TD_LAND:
                self._pb_air[j] = False
                self._pb_td = self.t
        c, s_ = np.cos(self.bias), np.sin(self.bias)
        fwd = c * f[:, 0] - s_ * f[:, 1]      # rack-frame x offsets of the ankles from the pelvis
        self._pb_mid = float(np.mean(fwd))

    def _phase_brake_ok(self):
        """True: brake now. Called only when the legacy brake condition holds."""
        ex = -self.range - self.goal[0]
        pred = ex + self._pb_mid
        since = None if self._pb_td is None else self.t - self._pb_td
        # Brake now unless short and early: a deferral ends at the next lift-off, 0.45 s after the last touchdown, at the
        # pelvis cap, or (v5, review) just before the walk deadline so a deferral never turns into an 'Approach timeout'.
        near_deadline = self.t >= getattr(self, 'walk_deadline', 5.6) - .05
        # v6: once deferred, stay deferred (latch). The 10 Hz range against the 50 Hz feet offset makes pred jitter by a few
        # mm; re-testing it let dev seed 3459 cross back over PB_SHORT and brake early (v4).
        short = getattr(self, '_pb_deferring', False) or pred < self.PB_SHORT
        ok = (not short or ex >= self.PB_CAP or since is None or since >= self.PB_LATE_S
              or any(self._pb_air) or near_deadline)
        self._pb_deferring = not ok
        self.pb_log.append([round(self.t, 3), round(ex, 4), round(pred, 4), None if since is None else round(since, 3),
                            int(any(self._pb_air)), int(ok)])
        return ok

    def _retry(self):
        """Walk forward again from the settled stance (closed loop, bounded by max_retries)."""
        self.retries+=1
        self.halt=None
        self.active_brake=self.retry_brake_lead
        self.walk_deadline=self.t+self.retry_budget_s
        self.stage='SONIC visual approach (retry %d)'%self.retries
        self.info.update(retries=self.retries)

    def _begin_transition(self):
        q=self._estimated_pose()
        err=q[:2]-self.goal[:2]
        yaw=sonic.rotation(q[3:7])
        if (abs(err[0])>.075 or abs(err[1])>.075 or
                abs(np.arctan2(yaw[1,0],yaw[0,0]))>.16):
            self.reason='Stopped outside the approach corridor'
            return
        if self.retries<self.max_retries and err[0]<-self.retry_entry_tol:   # undershoot only: an overshoot cannot be re-walked
            self._retry()
            return
        self.nom=q.copy()
        # Keep the feet in their measured stance; never replace the leg angles
        # with a different prerecorded stance.
        self.nom[19:]=self.goal[19:]
        path=np.linspace(q,self.nom,45)
        # Lead the elbow swing by abducting the unloaded shoulder.
        path[:,23]=np.interp(np.linspace(0,1,len(path)),[0.,.30,.7,1.],
                             [q[23],max(.45,self.nom[23]),max(.45,self.nom[23]),self.nom[23]])
        try:
            self.bank=self.arm.bank(path)
        except Unreachable as exc:
            self.reason='Stance transition blocked: '+str(exc)
            return
        self.ramp=self.t
        self.stage='Raise torso and arm for observation'

    def _visual(self,obs):
        hit=rack_front(self.m,self.d,obs.depth,self.range,self.bias,noise_spec=self.noise_spec)
        if hit is None:
            return
        distance,bias,edge,n=hit
        if abs(bias)>.18 or abs(self.edge_y-edge-self.goal[1])>.24:
            return
        self.range,self.bias,self.y=distance,bias,self.edge_y-edge
        self.last_seen=obs.frame_s
        self.info.update(range_m=distance,lateral_m=float(self.y),heading_bias_rad=bias,
                         support_pixels=n,frame_s=obs.frame_s)

    def _walk(self,obs):
        d,job=self.d,self.job
        if self.phase_brake:
            self._gait_track(obs)
        R=sonic.rotation(d.qpos[3:7])
        yaw=np.arctan2(R[1,0],R[0,0])+self.bias
        twist=np.zeros(3)
        if self.t>=.5 and self.halt is None:
            if self.t-self.last_seen>.3:
                self.reason='Rack lost'
            elif self.range < -self.goal[0]+self.active_brake and (not self.phase_brake or self._phase_brake_ok()):
                self.stage='SONIC brake and settle'
                self.halt=self.t
            elif self.t>=self.walk_deadline:
                if self.retries:
                    # Retry budget spent: brake where we are and let the stance check decide (no failure here).
                    self.stage='SONIC brake and settle'
                    self.halt=self.t
                else:
                    self.reason='Approach timeout'
            else:
                self.stage='SONIC visual approach'
                vx=min(.32,.15+.45*(self.range+self.goal[0]-.065))
                if self.phase_brake and getattr(self,'_pb_deferring',False):
                    vx=max(.15,vx)                      # v5 (review): keep the deferred creep at the gait threshold
                if self.retries:
                    vx=max(self.retry_min_speed,vx)     # 0.15 m/s stalls the gait; keep the retry above threshold
                vy=np.clip(1.35*(self.goal[1]-self.y),-.135,.135)
                twist=np.array([vx*np.cos(yaw)+vy*np.sin(yaw),vy*np.cos(yaw)-vx*np.sin(yaw),
                                np.clip(-1.2*yaw,-.32,.32)])
        self.last_twist=twist
        self.network.command(twist)
        self.info.update(twist=twist.tolist(),sonic_calls=self.network.tracker.calls,
                         plans=self.network.plans,heading_rad=float(yaw))
        if self.halt is not None and self.t-self.halt>=1.45:
            if self.t-self.last_seen>.16:
                self.reason='Lost rack while settling'
            elif np.max(np.abs(obs.rates[:12]))<.2 and np.linalg.norm(obs.gyro)<.1:
                self._begin_transition()
            elif self.t-self.halt>2.5:
                self.reason='Leg motion still above settle tolerance'

    def tick(self,obs):
        if obs.t<self.t or obs.t-self.t>.00101:
            raise ValueError('Approach requires one sample per physics step')
        d,job=self.d,self.job
        if obs.t>self.t:
            mj.mju_quatIntegrate(d.qpos[3:7], obs.gyro, obs.t-self.t)
        self.t=obs.t
        d.qpos[7:]=obs.joints
        d.qvel[6:]=obs.rates
        d.qvel[3:6]=obs.gyro
        if obs.depth is not None:
            self._visual(obs)
        if self.ramp is None and not round(self.t*1000)%20 and not self.reason:
            self._walk(obs)
        torque=job.kp*(job.targetq-d.qpos[self.qa])-job.kd*d.qvel[self.va]
        if self.ramp is not None:
            ell=self.t-self.ramp
            u=np.clip((ell-.28)/1.55,0.,1.)
            angles,ff=self.bank
            frac=u*u*(3.-2.*u)*(len(angles)-1)
            k=int(frac)
            h=min(k+1,len(angles)-1)
            q=angles[k]+(frac-k)*(angles[h]-angles[k])
            target_ff=ff[k]+(frac-k)*(ff[h]-ff[k])
            tgt=target_ff+self.arm.kp*(q-d.qpos[self.qa])-self.arm.kd*d.qvel[self.va]
            w=np.clip(ell/.25,0.,1.)
            torque+=w*(tgt-torque)
            if sonic.rotation(d.qpos[3:7])[2,2]<.965:
                self.reason='Excess pelvis tilt during transition'
            if ell>=2.2 and obs.depth is not None:
                est=self._estimated_pose()
                if self.t-self.last_seen>.15:
                    self.reason='No recent rack estimate at observation stance'
                elif np.max(abs(est[:2]-self.goal[:2]))>.075:
                    self.reason='Observation stance outside approach tolerance'
                elif abs(est[2]-self.goal[2])>.04:
                    self.reason='Unexpected stance height'
                elif np.linalg.norm(obs.gyro)>.1 or np.max(abs(obs.rates[:12]))>.2:
                    if ell>3.2:self.reason='Could not settle at observation stance'
                else:
                    self.nom[:7]=est[:7]
                    self.imu=est[3:7].copy()
                    self.ready=True
                    if self.ready_estimate is None and np.all(np.isfinite(est[:7])):
                        self.ready_estimate=dict(range=float(self.range), y=float(self.y), bias=float(self.bias),
                                                 frame_s=float(self.last_seen), est=est[:7].tolist())
                    self.stage='Ready for head registration'
                    self.info['estimated_base']=est[:7].tolist()
        if self.reason:
            self.stage='Approach stopped'
        self.info.update(phase=self.stage,ready=self.ready,reason=self.reason)
        # Logged heading must track the current estimate, not the last walking tick.
        Rc=sonic.rotation(d.qpos[3:7])
        self.info['heading_rad']=float(np.arctan2(Rc[1,0],Rc[0,0])+self.bias)
        return np.clip(torque,self.limits[:,0],self.limits[:,1]),self.stage,0.,self.reason,self.info if obs.depth is not None else None

