"""Use the existing rack-relative serial/depth thresholds on one actual head camera."""
import numpy as np
from sim_kitting.fullstack.onboard_top_empty import HeadSerial,depth_survey
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz,smooth

def attach(p, active, *, observe_only=False):
    reader=HeadSerial();notes=[];window=[]
    original_fail=p._fail; normal=p._run_task_policy; routine=p.update
    axes=np.array([p.model.actuator(k).id for k in ('waist_yaw_joint','waist_pitch_joint')])
    start={}; control={}; delivered={}

    def fail(reason):
        if reason!='receiver_support_unconfirmed':
            return original_fail(reason)
        p.phase='inspect_seated_hatch'
        p.phase_start=p.clock;p.stage_age=0.
        tcp=p.data.site('grasp_center')
        start['hand']=p._in_map(tcp.xpos).copy()
        start['R']=tcp.xmat.reshape(3,3).copy()
        start['waist']=p.data.qpos[p.qadr[axes]].copy()
        control['q']=start['waist'].copy()

    def run():
        if p.phase!='inspect_seated_hatch':return normal()
        p._leg(np.zeros(3))
        if active and p.stage_age<=1.:
            goal=start['hand']+smooth(min(1.,p.stage_age/.85))*np.array([-.105,0.,.012])
            p.targetq[p.arm_a]=p._ik(p._in_native(goal), start['R'], p.targetq[p.arm_a])
        frame=delivered.get('head')
        if frame is not None and abs(frame.timestamp-p.clock)>1e-5:
            frame=None
        if frame is not None:
            rack=depth_survey(frame,p.tags,reader.reader.detector)
            target=p._in_native(p.dest)
            desired=rz(YAW['target'])@p.place_rotation
            pair=reader.locate(frame,*rack,p.part_type,p.orders[p.order_index]['serial'],target,desired) if rack else None
            value=dict(t=float(frame.timestamp),rack=rack is not None,serial_pose=pair is not None)
            if pair:
                pos,R=pair
                h=p.data.cam('g1_head_rgb');tcp=p.data.site_xpos[p.tool_id]
                measured_hand=rack[0]+rack[1]@(h.xmat.reshape(3,3).T@(tcp-h.xpos))
                gap=1000*np.linalg.norm(measured_hand-pos)
                mm=1000*np.linalg.norm(pos-target)
                deg=np.degrees(np.arccos(np.clip((np.trace(desired.T@R)-1)/2,-1,1)))
                value.update(position_error_mm=float(mm),orientation_error_deg=float(deg),hand_clearance_mm=float(gap))
                if mm<45 and deg<=20 and gap>130:
                    window.append((frame.timestamp,pos.copy()))
                else:window.clear()
            else:window.clear()
            stable=(len(window)>=3 and np.max(np.linalg.norm(np.diff(np.stack([r[1] for r in window[-3:]]),axis=0),axis=1))<.006)
            value['verified']=bool(stable);notes.append(value)
            if stable and not observe_only:
                p.phase='seated_hatch_verified';p.status='complete'
                return
        if p.stage_age>=7.:
            original_fail('postsettle_inspection_unconfirmed')

    def update(sample,frames):
        # Tap the original sensor packet at the controller boundary. The existing
        # top-row wrapper strips depth from all custom phase names.
        delivered.clear()
        if 'head' in frames and p.phase=='inspect_seated_hatch':
            delivered['head']=frames['head']
        output=routine(sample,frames)
        if p.phase=='inspect_seated_hatch' and active and p.stage_age>=1.:
            # Rotate the real torso after withdrawing the right hand.
            aim=np.array([-.35, .16 if p.stage_age<3.5 else .30])
            control['q']+=np.clip(aim-control['q'],-.008,.008)
            output[axes]=control['q']
        return output

    p._fail=fail;p._run_task_policy=run;p.update=update
    return notes
