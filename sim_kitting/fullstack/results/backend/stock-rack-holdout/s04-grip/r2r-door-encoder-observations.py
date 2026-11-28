"""Encoder-only alarm on saved records, scored by a separate read of the physical contacts."""
from pathlib import Path
import sys,json
import numpy as np,mujoco
from sim_kitting.fullstack.compact_job import FLANGE_FINGERS
groups=['thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1']
def assess(f):
    work=json.load(open(f/'onboard-score.json'));r=work['by_order'][0];bus=np.load(f/'robot-bus.npz')
    history=work['provenance']['vision']['events']
    opened=next((e['t'] for e in history if e.get('phase')=='open'),None)
    # Only the 'carry' state follows a measured/interpreted lift in the inspected policies.
    carry=next((e['t'] for e in history if e.get('phase')=='carry'),None)
    if carry is None:return dict(run=f.name,eligible=False)
    model=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml'))
    ids=[model.actuator('right_hand_'+n+'_joint').id for n in groups]
    armed=None; consecutive=0;signal=None;samples=[]
    for i,(phase,t) in enumerate(zip(bus['phase'],bus['time'])):
        if t<carry or (opened and t>=opened) or phase not in ('carry','orient_payload','preinsert','insert','lower'):continue
        resid=np.abs(FLANGE_FINGERS-bus['position'][i,ids])
        if max(resid[:3])>.04 and max(resid[3:])>.04:armed=t
        consecutive=consecutive+1 if armed is not None and max(resid)<.025 else 0
        if consecutive>=3:
            signal=i;break
    row=dict(run=f.name,eligible=True,phase=None,signal_s=None,accepted=r['accepted'],drop=r['drop'],open_s=opened,posted_stop=work['stop'])
    if signal is None:return row
    row.update(signal_s=round(float(bus['time'][signal]),3),phase=str(bus['phase'][signal]),nominal_residual_rad=np.round(resid,4).tolist())
    # Scorer only, never used by the seven-encoder detector.
    actual=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));d=mujoco.MjData(actual);tr=np.load(f/'trajectory.npz');unit=actual.body('part_%02d'%r['source']).id
    for i in range(max(0,signal-8),min(len(tr['time']),signal+30)):
        d.qpos[:]=tr['qpos'][i];mujoco.mj_kinematics(actual,d);mujoco.mj_comPos(actual,d);mujoco.mj_collision(actual,d)
        pair=d.contact.geom[:d.ncon];s=actual.geom_bodyid[pair]==unit;valid=s.any(1)&(d.contact.dist[:d.ncon]<=.0005);other=np.where(s[valid,0],pair[valid,1],pair[valid,0])
        digits=sorted({actual.body(actual.geom_bodyid[v]).name.split('_')[2] for v in other if actual.body(actual.geom_bodyid[v]).name.startswith('right_hand')})
        samples.append(dict(t=round(float(tr['time'][i]),3),digits=digits, floor=actual.geom('floor').id in other,z=round(float(d.xpos[unit][2]),4)))
    row['scorer_window']=samples
    return row
root=Path('sim_kitting/fullstack/results/onboard');fs=sorted(root.glob('stock-pilot-am-*-head-rgbd-s*'))
fs=[f for f in fs if (f/'onboard-score.json').exists() and len((j:=json.load(open(f/'onboard-score.json')))['by_order'])==1 and j['by_order'][0]['family']=='back_door_finisher']
for rid in ('door-m-confirm-1700569-head-rgbd-s07','door-m-blind-1339369626-head-rgbd-s07','insertion-e-2073922251-head-rgbd-s04','receiver-l-2073922251-head-rgbd-s04'):
    fs.append(root/rid)
results=[assess(f) for f in fs]
Path(sys.argv[1]).write_text(json.dumps(results,indent=2,default=lambda v:v.item() if isinstance(v,np.generic) else str(v))+'\n')
for r in results:
    print(r['run'],r['eligible'],r.get('signal_s'),r.get('phase'),r.get('drop'))
