"""Closed-hand release gate using only head images and the robot's encoder model."""
import numpy as np
from sim_kitting.fullstack.onboard_vision import OnboardVision
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz


def attach(policy):
    detector=OnboardVision()
    decision=[]
    samples=[]
    reads=[]
    original_run=policy._run_task_policy
    original_goto=policy._goto

    def update():
        if policy.phase=='lower' and policy.part_type=='upper_hatch_finisher':
            frame=policy.camera_frames.get('head')
            if frame is not None:
                camera=policy.data.cam('g1_head_rgb')
                expected=policy._in_native(policy.dest)
                rotation=rz(YAW['target'])@policy.place_rotation
                reading=detector.locate_part(frame,camera.xpos.copy(),camera.xmat.reshape(3,3).copy(),policy.part_type,
                                             expected,rotation,unit=policy.orders[policy.order_index]['serial'])
                observation=dict(t=float(frame.timestamp),center_seen=reading is not None)
                if reading is not None:
                    pos,attitude=reading
                    offset=policy._in_map(pos)-policy.dest
                    angle=np.degrees(np.arccos(np.clip((np.trace(rotation.T@attitude)-1)/2,-1.,1.)))
                    close=bool(np.linalg.norm(offset[:2])<=.025 and abs(offset[2])<=.008 and angle<=12.)
                    observation.update(offset_mm=np.round(1000*offset,1).tolist(),angle_deg=round(float(angle),2),near_shelf=close)
                    if close:
                        samples.append((frame.timestamp,pos.copy(),float(policy.data.site('grasp_center').xpos[2])))
                    else:
                        samples.clear()
                else:
                    samples.clear()
                reads.append(observation)
        original_run()

    def transition(next_phase):
        if policy.phase!='lower' or next_phase!='open' or policy.part_type!='upper_hatch_finisher':
            return original_goto(next_phase)
        window=[s for s in samples if policy.clock-s[0]<=.60]
        supported=False
        if (len(window)>=3 and policy.clock-window[-1][0]<=.20 and window[-1][0]-window[0][0]>=.16):
            a=np.stack([s[1] for s in window])
            shift=np.max(np.linalg.norm(a-a[0],axis=1))
            wrist_drop=window[0][2]-window[-1][2]
            supported=bool(shift<=.003 and wrist_drop>=.005)
        decision.append(dict(t=float(policy.clock),fresh_close_observations=len(window),qualified=supported))
        if supported:
            return original_goto(next_phase)
        if policy.stage_age>=2.8:
            return policy._fail('receiver_support_unconfirmed')
        return None

    policy._run_task_policy=update
    policy._goto=transition
    return {'observations':reads,'checks':decision}
