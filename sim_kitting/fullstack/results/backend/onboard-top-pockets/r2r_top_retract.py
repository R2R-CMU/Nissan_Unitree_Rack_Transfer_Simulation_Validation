"""Clear the top shelf with a short straight arm retraction before stepping backward."""
import numpy as np
from sim_kitting.fullstack.compact_cell import world,local,YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.onboard_top_empty import depth_survey

def install_top_retraction(p):
    old=p._run_task_policy
    class Retraction:
        def __init__(self):
            self.start=None;self.camfix=None;self.poslast=None;self.vel=np.zeros(2);self.h=None;self.fixes=0;self.trace=[]
        def run(self):
            if p.phase!='extract' or p.source_slot>=5:
                self.start=None;return old()
            d=p.data;h=d.cam('g1_head_rgb');head=p.camera_frames.get('head');phys_eye=d.cam('g1_head_rgb')
            if head is not None:
                loc=depth_survey(head,p.tags,p.vision.tags)
                if loc is not None:
                    mat=loc[1]@h.xmat.reshape(3,3).T;self.camfix=(mat,loc[0]-mat@h.xpos);self.fixes+=1
            if self.camfix is None:self.camfix=(np.eye(3),np.zeros(3))
            mat,trans=self.camfix;pel=mat@d.body('pelvis').xpos+trans;wrist=mat@d.site_xpos[p.tool_id]+trans
            orient=mat@d.body('pelvis').xmat.reshape(3,3)
            if self.start is None:
                self.start=pel.copy();self.h=wrist.copy();self.retreat=0.;self.last=wrist.copy();self.poslast=pel[:2].copy()
                self.wrist_axis=mat@d.site_xmat[p.tool_id].reshape(3,3);self.walk_goal=self.start.copy();self.travel=0.
            self.vel=.88*self.vel+.12*np.clip((pel[:2]-self.poslast)/.02,-1,1);self.poslast=pel[:2].copy()
            # First retract the hand straight out of the pocket while the feet hold position.
            tcp_goal=self.h-np.array([self.retreat,0,0])
            track_uncertain= abs(wrist[1]-tcp_goal[1])>.035 or abs(wrist[2]-tcp_goal[2])>.040 or wrist[0]-tcp_goal[0]>.030
            if not track_uncertain:
                self.retreat=min(.290,self.retreat+.0026)
            actual_pull=self.h[0]-wrist[0]
            # Move the feet only after the hand has cleared the first 95 mm.
            if actual_pull>=.095 and not track_uncertain:
                self.travel=min(.295,self.travel+.0024)
            self.walk_goal[0]=self.start[0]-self.travel
            command=2.4*(self.walk_goal[:2]-pel[:2])-.60*self.vel
            dyaw=np.arctan2(orient[1,0],orient[0,0])
            p.cmd=np.r_[np.clip(orient[:2,:2].T@command,[-.18,-.13],[.15,.13]),np.clip(-1.4*dyaw,-.18,.18)]
            p._leg(p.cmd)
            target=self.h-[self.retreat,0,0];p.targetq[p.arm_a]=p._ik(mat.T@(target-trans),mat.T@self.wrist_axis,p.targetq[p.arm_a])
            p.targetq[p.fing_a]=p.closure*p.hand_shut
            if len(self.trace)%3==0: self.trace.append((round(p.clock,3),round(actual_pull,3),round(self.retreat,3),int(track_uncertain)))
            else:self.trace.append(None)
            if actual_pull>=.265 and self.start[0]-pel[0]>.175:p._goto('carry')
            elif p.stage_age>8.:p._fail('top_retraction_not_clear')
    r=Retraction();p._run_task_policy=r.run;return r
