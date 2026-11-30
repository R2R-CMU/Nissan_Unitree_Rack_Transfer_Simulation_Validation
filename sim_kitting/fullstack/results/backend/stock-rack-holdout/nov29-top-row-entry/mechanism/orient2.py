"""Scorer-side diagnostic: replay the controller from its recorded sensors and, at each placement-orientation check,
compare what it measured with the plant truth. Truth is never fed to the controller."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R, physics, onboard_recovery
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
def ang(A,B): return math.degrees(math.acos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]; fam=sys.argv[3]; stops=sys.argv[4:]
log=[]
inner=onboard_recovery.InspectionPolicy._placement_from_observation
def patched(self,pose):
    deg=inner(self,pose); frame=self.data.site_xmat[self.tool_id].reshape(3,3)
    log.append((float(self.data.time),self.phase,deg,frame.T@pose[1],getattr(self.vision,'last_part_method',None),id(self)))
    return deg
onboard_recovery.InspectionPolicy._placement_from_observation=patched
R.dark_camera_check=lambda *a,**k:{}
for x in res['rows']:
    if x['arm']!=arm or x['family']!=fam or (stops and not any(x['stop'].startswith(s) for s in stops)): continue
    f=RUNS/x['run']; log.clear()
    try: R.replay(f)
    except Exception as e: print('replay error',e)
    tr=np.load(f/'trajectory.npz',allow_pickle=True); plant=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); pd=mujoco.MjData(plant)
    body=plant.body(str(tr['active_part'][0])).id; tool=plant.site('grasp_center').id
    family=json.load(open(f/'onboard-score.json'))['by_order'][0]['family']; target=rz(YAW['target'])@placement_rotation(family)
    print('S%02d>D%02d %-6s %s'%(x['source'],x['destination'],'seated' if x['seated'] else '',x['stop'][:28]))
    for t,ph,deg,inhand,method,_ in log:
        i=min(int(np.searchsorted(tr['time'],t)),len(tr['time'])-1); pd.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(plant,pd)
        T=pd.site_xmat[tool].reshape(3,3); P=pd.xmat[body].reshape(3,3)
        print(f'    {t:6.2f} {ph:14s} {str(method):26s} measured placement error {deg:5.1f}°  true {ang(target,P):5.1f}°  in-hand orientation measurement error {ang(inhand,T.T@P):5.1f}°')
