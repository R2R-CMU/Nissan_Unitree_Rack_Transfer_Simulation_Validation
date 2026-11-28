"""Check the sensor prediction against withheld physical pose at the same exposure."""
import json,sys
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
def angle(q):
    return float(np.degrees(np.arccos(np.clip((np.trace(q)-1)/2,-1,1))))
def analyze(name):
    data=json.loads(Path('/tmp/r2r-holdout-d02-'+name+'.json').read_text())
    f=Path('sim_kitting/fullstack/results/onboard')/name
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    trace=np.load(f/'trajectory.npz'); body=m.body('part_02').id;goal,goal_R=target_point(m,body,1,'lh_upper_b_pillar')
    start=float(trace['time'][np.flatnonzero(trace['phase']=='insert')[0]])
    rows=[]
    for r in data['optics']:
        if r['phase'] not in ('preinsert','insert') or 'predicted_part_in_rack_m' not in r or r['t']>start+2. or r['t']<start-.8:continue
        i=np.argmin(abs(trace['time']-r['t']))
        d.qpos[:]=trace['qpos'][i];mujoco.mj_kinematics(m,d)
        gt=d.xpos[body]; gtR=d.xmat[body].reshape(3,3)
        obs=r['predicted_part_in_rack_m'];obsR=np.array(r['predicted_world_rotation'])
        rows.append({'t':r['t'],'anchor_age_s':round(r['t']-r['anchor_t'],3),'estimated_clearance_mm':round(1000*(obs[2]-goal[2]),1),'actual_clearance_mm':round(1000*(gt[2]-goal[2]),1),'observed_angle_deg':round(angle(goal_R.T@obsR),2),'actual_angle_deg':round(angle(goal_R.T@gtR),2),'orientation_error_deg':round(angle(gtR.T@obsR),2)})
    return {'run':name,'start':start,'rows':rows}
cohort=[analyze(n) for n in sys.argv[1:]]
Path('/tmp/r2r-stock-d02-height.json').write_text(json.dumps(cohort,indent=2))
for r in cohort:
    print(r['run'], min(r['rows'],key=lambda z:abs(z['t']-r['start'])))
    x=r['rows'];print('abs height error mean/max:',np.mean([abs(v['estimated_clearance_mm']-v['actual_clearance_mm']) for v in x]),max(abs(v['estimated_clearance_mm']-v['actual_clearance_mm']) for v in x),'mean angle error:',np.mean([v['orientation_error_deg'] for v in x]))
