"""This process never receives a plant model, base or part poses, contacts, or evaluator data."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import mujoco as mj
from .job import read,sha
from .motion import Pick,observe_qpos as dock_qpos,INDEX_CLEAR_M
from .vision import make_spec,estimate,mask_points,intrinsics,_inputs,_cad
from .grasps import rank
from .sensor_contract import validate

@dataclass(frozen=True, slots=True)
class Sample:
    t: float
    joints: np.ndarray
    rates: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray
    rgb: np.ndarray|None=None
    depth: np.ndarray|None=None
    frame_s: float|None=None
    # Two scalars: normal force on the right index and thumb distal pads (N). Docked grasp runs only.
    tactile: np.ndarray|None=None

class Controller:
    def __init__(self,root,order,lib):
        self.root=Path(root)
        self.slot=order['source']
        self.nom=dock_qpos(self.root,self.slot)
        self.imu=self.nom[3:7].copy()
        self.t=0.
        self.lib=lib
        self.observed=False
        self.hold=Pick(self.root,self.slot,None,[],start=self.nom)
        self.pick=None
        self.retries=0
        self.recapture_pending=False
        self.info={'samples':lib['count'],'library':len(lib['candidates']),'ranked':0,
                   'candidate':None,'reason':'','confidence':None,'rejected':[]}
    def observe(self,obs):
        self.observed=True
        self.recapture_pending=False
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.frame_s)
        result=estimate(obs.rgb,obs.depth,spec)
        self.info.update(confidence=result.get('confidence',0.),vision=result)
        if not result['ok']:
            self.info['reason']=result['reason']
            return
        T=np.linalg.inv(spec['T_camera_rack'])@np.asarray(result['T_camera_part'])
        self.info['estimated_pose']=T.tolist()
        options=rank(self.lib,T,limit=max(8,len(self.lib['candidates'])))
        # Within half a point of the best fully drawn fixture grip, prefer more
        # available closure to take up small tracking errors on long withdrawals.
        if options and options[0].get('bench_full'):
            cutoff=options[0]['sort_score']-.5
            options.sort(key=lambda c:(c.get('bench_full') and c['sort_score']>=cutoff,
                                      c.get('closure_allowance_rad',0.) if c['sort_score']>=cutoff else 0.,
                                      c['sort_score']),reverse=True)
        self.info['ranked']=len(options)
        if not options:
            self.info['reason']='No collision-free grasp in this library'
            return
        # A retry re-plans from the measured configuration, so the approach starts where the hand is.
        self.pick=Pick(self.root,self.slot,T,options,start=(q if self.retries else self.nom))
        self.pick.retry_enabled=(self.retries==0)
        self.info['rejected']=self.pick.rejected
        if INDEX_CLEAR_M>0:self.info['index_clearance']=dict(self.pick.clearance or {},plan_s=round(self.pick.plan_s,3),rejected=[r['reason'] for r in self.pick.rejected][:3])
        c=self.pick.candidate
        if c is None:self.info['reason']=self.pick.hold_reason
        else:self.info['candidate']=c['id']
    def verify_exit(self,obs):
        # Bound the unseen end even if grip feedback is positive. The grasp
        # transform is a hypothesis only. It is never proof of retention.
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.frame_s)
        s,part,path,T=_inputs(spec)
        arm=self.pick.arm
        arm.d.qpos[:]=q
        mj.mj_kinematics(arm.m,arm.d)
        wrist=arm.d.body('right_wrist_yaw_link')
        H=np.eye(4);H[:3,:3]=wrist.xmat.reshape(3,3);H[:3,3]=wrist.xpos
        A=H@np.linalg.inv(np.asarray(self.pick.candidate['T_part_hand']))
        V,_,_=_cad(path)
        rear=float((V@A[0,:3]).max()+A[0,3])
        _,points=mask_points(obs.rgb,obs.depth,s,T,intrinsics(obs.depth.shape))
        reason=('Far end still inside the source opening' if rear>-.025 else
                'Opening still occupied or occluded' if len(points)>45 else
                'Grip and full clearance need independent confirmation')
        self.info['exit_check']=dict(projected_rear_mm=round(rear*1000,1),
                    opening_samples=len(points),cleared=False,reason=reason)
        self.info['reason']=reason

    def tick(self,obs):
        if not isinstance(obs,Sample) or obs.t<self.t or obs.t-self.t>.01:
            raise ValueError('Invalid observation or sensor clock')
        if obs.t>self.t:mj.mju_quatIntegrate(self.imu,obs.gyro,obs.t-self.t)
        self.t=obs.t
        if obs.rgb is not None and (not self.observed or self.recapture_pending):self.observe(obs)
        elif obs.depth is not None and self.pick and self.pick.candidate is not None:
            self.verify_exit(obs)
            return None,'Check extraction',self.pick.grip_effort,self.info['reason'],self.info
        policy=self.pick or self.hold
        cmd=policy.step(obs.joints,obs.rates,self.imu,.001,obs.tactile)
        phase=policy.phase if self.pick else 'Settle at source'
        if self.pick and self.pick.done:self.info['reason']=self.pick.reason
        if self.pick and self.pick.done and self.pick.reason=='index pad contact: retry':
            # One retry: ask the engine for a fresh head image, then re-observe and re-plan.
            self.retries+=1
            self.recapture_pending=True
            self.info['retry_t']=round(obs.t,4)
            return np.zeros(43),'Retry approach',float(policy.grip_effort),self.info['reason'],{'recapture_request':True}
        return cmd,phase,float(policy.grip_effort),self.info['reason'],self.info if obs.rgb is not None else None

class Mission:
    """The estimated pose and the current encoder stance cross the walk-to-pick boundary."""
    def __init__(self,root,order,lib,weights=None):
        self.last_tick=self.last_image=None
        self.pick=Controller(root,order,lib)
        self.approach=None
        if weights:
            from .approach_align import AlignedApproach as Approach
            self.approach=Approach(root,order['source'],Path(weights))
    def tick(self,obs):
        validate(obs,self.last_tick)
        if obs.frame_s is not None:
            if self.last_image is not None and obs.frame_s <= self.last_image:
                raise ValueError('Repeated or reordered image')
            self.last_image=obs.frame_s
        self.last_tick=obs.t
        if self.approach:
            dock=self.approach
            cmd,phase,effort,reason,data=dock.tick(obs)
            if dock.ready and not reason:
                p=self.pick
                p.nom=dock.nom.copy()
                p.imu=dock.imu.copy()
                p.hold=Pick(p.root,p.slot,None,[],start=p.nom)
                p.t=obs.t
                self.approach=None
            return cmd,phase,effort,reason,({'dock':data} if data else None)
        return self.pick.tick(obs)

def run_policy(pipe,root,order,lib,weights=None):
    try:
        worker=Mission(root,order,lib,weights)
        pipe.send('ready')
        while True:
            data=pipe.recv()
            if data is None:return
            pipe.send(worker.tick(data))
    except EOFError:pass
    except Exception as e:
        pipe.send({'error':str(e)})
        raise
    finally:pipe.close()
