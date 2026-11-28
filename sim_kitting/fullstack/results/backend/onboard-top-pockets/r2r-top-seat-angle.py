"""Test the unchanged pocket with a CAD-checked yaw and positive optical release guard."""
import numpy as np
from sim_kitting.fullstack.compact_cell import world,YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.onboard_top_pocket import TopPocket
from r2r_rack_optical import rack_optical_pose

class AngleSeat(TopPocket):
    def __init__(self, policy):
        super().__init__(policy)
        self.wrist_setback=0.
        self.release_seen=[];self.last_time=-np.inf
        self.original_rotation=None
    def transition(self,phase):
        p=self.policy
        if self.active() and phase=='preinsert' and not self.adjusted:
            pitch=np.radians(5.);R=rz(np.radians(12.))@np.array([[np.cos(pitch),0,np.sin(pitch)],[0,1,0],[-np.sin(pitch),0,np.cos(pitch)]])
            # Retain the measured flange-to-palm relationship. Only the
            # commanded tool pose moves; the nominal inspection goal stays.
            p.place=p.dest+R@(p.place-p.dest)+np.array([-.040,-.010,.0043])
            p.rot=R@p.rot
        if self.active() and phase=='open' and p.phase=='lower':
            if not self.release_seen or p.clock-self.release_seen[-1]>.25 or len(self.release_seen)<2:
                if p.stage_age<1.6:return
                self.notes.append(dict(t=p.clock,reason='top_hatch_seat_unseen',bilateral_encoders=bool(p._bilateral()),fixes=len(self.release_seen)))
                p._fail('top_hatch_seat_unseen');return
        super().transition(phase)
    def update(self,sample,frames):
        p=self.policy
        result=super().update(sample,frames)
        if p.phase=='lower' and self.active() and 'head' in p.camera_frames:
            f=p.camera_frames['head']
            if f.timestamp<=self.last_time:return result
            self.last_time=f.timestamp; h=p.data.cam('g1_head_rgb')
            extr=rack_optical_pose(p.vision,f,p.tags,h.xpos,h.xmat.reshape(3,3))
            fix=None
            if extr is not None:
                xyz=world('target',p.dest);R=rz(YAW['target'])@p.place_rotation
                fix=p.vision.locate_part(f,*extr,p.part_type,xyz,R,unit=p.orders[p.order_index].get('serial'))
                if fix is not None:
                    v,A=fix; deg=np.degrees(np.arccos(np.clip((np.trace(R.T@A)-1)/2,-1,1)))
                    if np.linalg.norm(v-xyz)<.045 and abs(v[2]-xyz[2])<.012 and deg<20 and p._bilateral():self.release_seen.append(float(f.timestamp))
                    else:self.release_seen=[]
        return result
def enable_top_pocket(p):
    s=AngleSeat(p);p._goto=s.transition;p.update=s.update;return s
