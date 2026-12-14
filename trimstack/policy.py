"""This process never receives a plant model, base or part poses, contacts, or evaluator data."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import mujoco as mj
from .job import read,sha
from .motion import Pick,observe_qpos as dock_qpos
from .vision import make_spec,estimate
from .grasps import rank

@dataclass(frozen=True)
class Sample:
    t: float
    joints: np.ndarray
    rates: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray
    rgb: np.ndarray|None=None
    depth: np.ndarray|None=None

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
        self.info={'samples':lib['count'],'library':len(lib['candidates']),'ranked':0,
                   'candidate':None,'reason':'','confidence':None,'rejected':[]}
    def observe(self,obs):
        self.observed=True
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.t)
        result=estimate(obs.rgb,obs.depth,spec)
        self.info.update(confidence=result.get('confidence',0.),vision=result)
        if not result['ok']:
            self.info['reason']=result['reason']
            return
        T=np.linalg.inv(spec['T_camera_rack'])@np.asarray(result['T_camera_part'])
        self.info['estimated_pose']=T.tolist()
        options=rank(self.lib,T,limit=max(8,len(self.lib['candidates'])))
        self.info['ranked']=len(options)
        if not options:
            self.info['reason']='No collision-free grasp in this library'
            return
        self.pick=Pick(self.root,self.slot,T,options,start=self.nom)
        self.info['rejected']=self.pick.rejected
        c=self.pick.candidate
        if c is None:self.info['reason']=self.pick.hold_reason
        else:self.info['candidate']=c['id']
    def tick(self,obs):
        if not isinstance(obs,Sample) or obs.t<self.t or obs.t-self.t>.01:
            raise ValueError('Invalid observation or sensor clock')
        if obs.t>self.t:mj.mju_quatIntegrate(self.imu,obs.gyro,obs.t-self.t)
        self.t=obs.t
        if obs.rgb is not None and not self.observed:self.observe(obs)
        policy=self.pick or self.hold
        cmd=policy.step(obs.joints,obs.rates,self.imu,.001)
        phase=policy.phase if self.pick else 'Settle at source'
        if self.pick and self.pick.done:self.info['reason']=self.pick.reason
        return cmd,phase,float(policy.grip_effort),self.info['reason'],self.info if obs.rgb is not None else None

def run_policy(pipe,root,order,lib):
    try:
        worker=Controller(root,order,lib)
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
