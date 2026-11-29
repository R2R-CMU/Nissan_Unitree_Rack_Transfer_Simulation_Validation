"""Align encoder grip cues and the real camera response with independently scored contact loss."""
from pathlib import Path
import json
import sys
import mujoco
import numpy as np
from sim_kitting.fullstack.compact_job import FLANGE_FINGERS

folder,surfaces,output=map(Path,sys.argv[1:])
load=lambda p:json.loads(p.read_text())
score=load(folder/'onboard-score.json')
m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
joints=['thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1']
axes=np.array([m.actuator('right_hand_'+j+'_joint').id for j in joints])
with np.load(folder/'robot-bus.npz') as bus:
    t,ph,q,cmd=[bus[k] for k in ('time','phase','position','command')]
q=q[:,axes]; cmd=cmd[:,axes]
phase_mask=np.isin(ph,['extract','inspect_load'])
raw=np.abs(FLANGE_FINGERS-q)
stock_load=(raw[:,:3].max(axis=1)>.032)&(raw[:,3:].max(axis=1)>.032)
lag=(cmd[:,[1,3,5]]-q[:,[1,3,5]])*np.array([-1.,1.,1.])
signed_load=(lag[:,0]>.032)&(lag[:,1:].max(axis=1)>.032)

def periods(mask):
    ix0=np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int))==1)
    ix1=np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int))==-1)
    return [(float(t[i]),float(t[j-1])) for i,j in zip(ix0,ix1) if float(t[j-1]-t[i])>=.249]

contacts=load(surfaces)['by_phase']
events=score['provenance']['vision']['events']
unverified=score['stop']=='load_observation_missing'
loss=max((v['last_opposed']['t'] for k,v in contacts.items() if k in ('lift','extract','inspect_load') and v['last_opposed']),default=None)
inspection=next((e['t'] for e in events if e.get('phase')=='inspect_load'),None)
data=dict(run=folder.name,source_loss=unverified,last_grasp_faces_opposed_s=loss if unverified else None,
          inspection_began_s=inspection,final_stop_s=score['sim_seconds'],
          inspection_began_after_last_opposition_s=round(inspection-loss,3) if unverified and loss and inspection else None,
          help_after_last_opposition_s=round(score['sim_seconds']-loss,3) if unverified and loss else None)
for name,loaded in [('stock_absolute_residual',stock_load),('signed_command_residual',signed_load)]:
    periods_low=periods(phase_mask & ~loaded)
    post=periods(phase_mask & ~loaded & (t>loss)) if unverified and loss else []
    first=next((float(t[np.flatnonzero((t-start)>=.249)[0]]) for start,end in post),None)
    data[name]=dict(unloaded_intervals_ge250ms=periods_low,
        first_sustained_unload_after_last_opposition_s=first,
        latency_from_last_opposition_s=round(first-loss,3) if first else None)
output.write_text(json.dumps(data,indent=2)+'\n')
