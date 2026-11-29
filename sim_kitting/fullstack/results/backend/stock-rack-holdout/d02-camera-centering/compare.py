"""D02 paired camera-centering test in the frozen AQ2 robot controller."""
import argparse
from collections import deque
from hashlib import sha256
import json
from pathlib import Path
import time
import cv2
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_trials import HERE, policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_vision import OPTICAL_FROM_GL
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_labels import PrintedPartReader

class CameraReturn:
    """Save real successful head observations along with the camera-relative hand transform."""
    def __init__(self,entry,control):
        self.entry=entry
        self.original_observe=entry.observe
        self.original_ik=entry.p._ik
        entry.observe=self.observe
        self.reader=PrintedPartReader().detector
        self.history=deque()
        self.reference=None
        self.good_streak=0
        self.control=control
        self.commands=[]
        self.exposures=[]
        self.active=False
        self.image=None
        entry.p._ik=self.ik

    def optical(self):
        eye=self.entry.p.data.cam('g1_head_rgb')
        return eye.xpos.copy(), eye.xmat.reshape(3,3)@OPTICAL_FROM_GL

    def observe(self,frame):
        g=self.entry;p=g.p
        previous_seen=g.seen
        self.original_observe(frame)
        if p.phase not in ('carry','orient_payload','preinsert'):return
        while self.history and self.history[0][0]<p.clock-5.0:self.history.popleft()
        corners,ids,_=self.reader.detectMarkers(frame.rgb)
        h,w=frame.rgb.shape[:2];sight=None
        if ids is not None:
            faces=[c.reshape(4,2) for c,i in zip(corners,ids.flat) if i in g.faces]
            if faces:
                def margin(c):return min(c[:,0].min(),w-1-c[:,0].max(),c[:,1].min(),h-1-c[:,1].max())
                c=max(faces,key=margin);x,y=c.mean(axis=0);area=cv2.contourArea(c);m=float(margin(c))
                sight=dict(x=float(x),y=float(y),margin=m,area_px2=area)
                if g.seen==p.clock and self.reference is None:
                    origin,opt=self.optical();palm=p.data.site('grasp_center')
                    hand=opt.T@(palm.xpos-origin)
                    # Use measured depth only at valid marker pixels.
                    mask=np.zeros((h,w),np.uint8);cv2.fillConvexPoly(mask,np.rint(c).astype('int32'),1)
                    depth=frame.depth[mask.astype(bool)];depth=depth[np.isfinite(depth)&(depth>.1)&(depth<1.5)]
                    if len(depth):
                        K=frame.intrinsics();z=float(np.median(depth));target=hand.copy()
                        target[0]+=np.clip((.64*w-x)*z/K[0,0],-.16,.16)
                        target[1]+=np.clip((.54*h-y)*z/K[1,1],-.06,.06)
                        quality=m+min(25.,area/130.)
                        self.history.append((p.clock,quality,target,opt.T@palm.xmat.reshape(3,3),sight))
        if self.control==2 and self.active and g.inspection_since is not None:
            valid=(sight is not None and g.seen==p.clock and p._bilateral() and
                   .25*w<=sight['x']<=.8*w and sight['margin']>=22 and sight['area_px2']>=350)
            self.good_streak=self.good_streak+1 if valid else 0
            if self.good_streak<2:
                g.seen=previous_seen
        if self.active:
            self.image=frame.rgb.copy()
            self.exposures.append(dict(t=round(p.clock,3),pinch=bool(p._bilateral()),serial=sight))

    def ik(self,point,rotation,previous):
        g=self.entry;p=g.p
        if not self.active or g.inspection_since is None or not self.control:
            return self.original_ik(point,rotation,previous)
        if self.reference is None:
            if not self.history:return self.original_ik(point,rotation,previous)
            self.reference=max(self.history,key=lambda sample:sample[1])
        t,quality,target,attitude,sight=self.reference
        origin,opt=self.optical()
        desired=g.ik_original(origin+opt@target,opt@attitude,previous)
        if not self.commands or p.clock-self.commands[-1]>.2:self.commands.append(p.clock)
        return previous+np.clip(desired-previous,-.030,.030)

def run(seed,control,outdir):
    folder=HERE/'results/onboard'/f'stock-bpillar-aq2-{seed}-head-rgbd-s02'
    score=json.loads((folder/'onboard-score.json').read_text())
    events=score['provenance']['vision']['events']
    trigger=next(e['t'] for e in events if e.get('event')=='stock_pillar_reinspect_outside')
    recipe=json.loads((folder/'work-order.json').read_text())
    j=OnboardJob(orders=[(1,1)],seed=seed,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
    m,d=j.model,j.data;m.opt.timestep=.004;j.upper[:]=False
    p=j.policy;g=j.pillar_entry;watch=CameraReturn(g,control)
    bus=np.load(folder/'robot-bus.npz');tr=np.load(folder/'trajectory.npz')
    cut=np.flatnonzero(bus['time']<trigger-.032)[-1]
    photos=folder/'sensors';frames_by={(r['camera'],r['t']):r for r in json.loads((photos/'exposures.json').read_text())}
    last=-np.inf;worst=0.
    for i in range(cut+1):
        t=bus['time'][i]
        frames={k:camera_frame(photos,frames_by[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
        if frames:last=t
        q=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
        worst=max(worst,float(np.max(abs(q-bus['command'][i]))))
        assert worst<1e-7 and p.phase==tr['phase'][i],(i,t,worst,p.phase)
    j.targetq[:]=q;j.kp[:]=p.kp;j.kd[:]=p.kd;j.last_capture_time=last;j.next_frame=last+.12;j.phase=p.phase
    for name in ('qpos','qvel','ctrl'):getattr(d,name)[:]=tr[name][cut]
    d.time=tr['time'][cut];mujoco.mj_forward(m,d);t0=float(d.time);watch.active=True
    engine=factory_engine(j)
    part=m.body('part_02').id;goal,rot=target_point(m,part,1,'lh_upper_b_pillar')
    rows=[]; saved_margin=-1
    for i in range(500):
        if i%10==0:
            state=HERE/'results/onboard/.station.json'
            while state.exists() and json.loads(state.read_text()).get('status') in {'queued','running','rendering'}:time.sleep(1)
        engine.control_cycle(j);j.control_tick()
        if i%5==0 or j.final_evaluated:
            physical_R=d.xmat[part].reshape(3,3)
            rows.append(dict(t=round(float(d.time),3),phase=p.phase,score_distance_mm=round(1000*float(np.linalg.norm(d.xpos[part]-goal)),1),
                        score_angle_deg=round(float(np.rad2deg(np.arccos(np.clip((np.trace(rot.T@physical_R)-1)/2,-1,1)))),1)))
        if watch.exposures and watch.exposures[-1]['serial']:
            mark=watch.exposures[-1]['serial'];margin=mark['margin']
            if margin>saved_margin:
                saved_margin=margin
                cv2.imwrite(str(outdir/f'{seed}-{control}-visible.jpg'),cv2.cvtColor(watch.image,cv2.COLOR_RGB2BGR))
        if j.final_evaluated:break
    if not watch.exposures:raise RuntimeError('No new sensor exposures')
    cv2.imwrite(str(outdir/f'{seed}-{control}-last.jpg'),cv2.cvtColor(watch.image,cv2.COLOR_RGB2BGR))
    trial=dict(source=folder.name,seed=seed,condition=('saved_arm','image_center','centered_two_views')[control],samples_replayed=int(cut+1),max_action_delta=worst,
       initial_state_sha256=sha256(b''.join(tr[k][cut].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest(),start_s=t0,
       reference=None if watch.reference is None else {'t':watch.reference[0],'marker':watch.reference[-1]},
       end_s=float(d.time),terminal=p.phase,attempt_log=p.attempt_log,events=[e for e in p.events if e['t']>t0-.2],
       centering_control_observations=len(watch.commands),onboard_observations=watch.exposures,independent_physical_scores=rows)
    j.close()
    path=outdir/f'{seed}-{control}.json'
    path.write_text(json.dumps(trial,indent=2,allow_nan=False,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)))
    print(trial['seed'],trial['condition'],trial['terminal'],len(watch.exposures),sum(r['serial'] is not None for r in watch.exposures),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('seed',type=int);parser.add_argument('control',type=int);parser.add_argument('out',type=Path)
    args=parser.parse_args();run(args.seed,args.control,args.out)
