"""Pilot runs: door position relative to its destination pocket centre (rack frame: depth, lateral, height) at the
first tick of hand-open and at the end. Scorer-side. Usage: PYTHONPATH=<gh tree> python atopen.py  (from results/onboard)"""
import json,glob,collections,numpy as np,mujoco
from sim_kitting.fullstack import compact_cell as C
for f in sorted(glob.glob('stock-*-bdpilot-*-lane')):
    if not glob.glob(f+'/onboard-score.json'): continue
    s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]; t=np.load(f+'/trajectory.npz',allow_pickle=True)
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    ph=np.array([str(v) for v in t['phase']]); ap=collections.Counter(str(v) for v in t['active_part']).most_common(1)[0][0]; a=adr[ap]; q=t['qpos']
    k=np.where(ph=='open')[0]
    if not len(k): continue
    cen=C.local('target',C.world('target',C.cell('target',o['destination']-1)))
    p=(C.local('target',q[k[0],a:a+3])-cen)*1000; pe=(C.local('target',q[-1,a:a+3])-cen)*1000
    print('%-60s %-5s open: depth %5.0f lateral %5.0f height %5.0f | end: %5.0f %5.0f %5.0f | angle %s'%(f,'OK' if o['accepted'] else 'lost',*p,*pe,o.get('angular_error_deg')))
