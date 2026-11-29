"""Read terminal and guard-time contact evidence only after the archived or live trial is complete."""
from pathlib import Path
import json
import mujoco
import numpy as np
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parents[3]))
from onboard_drop_audit import first_drop

study=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
read=lambda p: json.loads(p.read_text())
def audit(folder,at=None, full=False):
    score=read(folder/'onboard-score.json')
    order=score['by_order'][0];src=order['source'];model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data=mujoco.MjData(model);body=model.body(f'part_{src:02d}').id;floor=model.geom('floor').id
    with np.load(folder/'trajectory.npz') as z:
        trace={key:z[key] for key in ('time','qpos','phase','order_index')}
    if at is None:at=trace['time'][-1]
    ix=int(np.argmin(np.abs(trace['time']-at)));floor_t=None;last_opposed=None;snapshot=None
    samples=range(ix+1) if full else (ix,)
    for i in samples:
        time=float(trace['time'][i]); data.qpos[:]=trace['qpos'][i]
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_collision(model,data)
        pairs=data.contact.geom[:data.ncon]; hit=model.geom_bodyid[pairs]==body
        mask=hit.any(axis=1)&(data.contact.dist[:data.ncon]<=.0005)
        others=np.where(hit[mask,0],pairs[mask,1],pairs[mask,0])
        digits=sorted({model.body(int(model.geom_bodyid[k])).name.split('_')[2] for k in others if model.body(int(model.geom_bodyid[k])).name.startswith('right_hand_')})
        if 'thumb' in digits and ('index' in digits or 'middle' in digits):last_opposed=time
        if floor in others and floor_t is None:floor_t=time
        if i==ix:snapshot=dict(t=round(time,3),phase=str(trace['phase'][i]),right_digits=digits,
            part_height_m=round(float(data.xpos[body,2]),4),support=sorted({model.geom(int(k)).name for k in others if not model.body(int(model.geom_bodyid[k])).name.startswith('right_hand_')}))
    result=dict(run=folder.name,trigger_or_terminal=snapshot)
    if full:
        result.update(first_floor_s=floor_t,last_opposed_s=last_opposed,
                      first_drop=first_drop(model,trace,0,src) if order['drop'] else None)
    return result

archive=read(study/'archived-screen.json')
results=[audit(root/r['run'],r['triggered']['t']) for r in archive if r['triggered']]
(study/'trigger-contacts.json').write_text(json.dumps(results,indent=2)+'\n')
fresh=[]
for src,seed in ((10,2826597556),(8,2081721030)):
    controls=[]
    for cohort in ('stock-tags94-ba','grip-loss-bf'):
        f=root/f'{cohort}-{seed}-head-rgbd-s{src:02d}'
        if not (f/'onboard-score.json').exists():continue
        score=read(f/'onboard-score.json')
        summary=audit(f,full=True)
        for key in ('cohort','initial_pose','profile','sim_seconds','stop','by_order','training_episodes','hardware'):summary[key]=score[key]
        summary['events']=[x for x in score['provenance']['vision']['events'] if x.get('event')=='closed_hand_unloaded']
        summary['camera_captures']=score['provenance']['vision']['camera_captures']
        summary['vision_audit']=score['provenance']['audit_passed']
        summary['replay']=read(f/'sensor-replay.json') if (f/'sensor-replay.json').exists() else None
        controls.append(summary)
    if len(controls)==2:
        assert controls[0]['initial_pose']==controls[1]['initial_pose']
        assert controls[0]['by_order'][0]['initial_pose']==controls[1]['by_order'][0]['initial_pose']
        with np.load(root/controls[0]['run']/'robot-bus.npz') as a,np.load(root/controls[1]['run']/'robot-bus.npz') as b:
            qa=a['command'];qb=b['command'];limit=min(len(qa),len(qb))
            differences=np.max(np.abs(qa[:limit]-qb[:limit]),axis=1)
            changed=np.flatnonzero(differences>1e-7)
            prefix=int(changed[0]) if len(changed) else limit
            controls[1]['matching_prefix_motor_commands']=prefix
            controls[1]['first_different_command_s']=round(float(b['time'][prefix]),3) if prefix<limit else None
    fresh.extend(controls)
(study/'matched-scores.json').write_text(json.dumps(fresh,indent=2)+'\n')
print('Archived stops checked',len(results),'matched trial records',len(fresh))
