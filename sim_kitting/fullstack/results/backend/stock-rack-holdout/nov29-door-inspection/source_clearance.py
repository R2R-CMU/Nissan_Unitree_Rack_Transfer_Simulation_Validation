"""Measure the part's rear edge when the stock program certifies withdrawal."""
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.compact_cell import MOUTH_X
from sim_kitting.fullstack.physics import rz
from sim_kitting.physics.industrial_cell import make_workpiece

def envelope(center,rotation,family):
    wb=ET.Element('worldbody')
    make_workpiece(wb,'drawing',family,0.)
    edge=-np.inf
    for g in wb.find('body').findall('geom'):
        if g.get('contype')!='2':
            continue
        pos=np.fromstring(g.get('pos'),sep=' ');size=np.fromstring(g.get('size'),sep=' ')
        r=rotation@rz(float(g.get('euler','0 0 0').split()[-1]))
        ext=size[0] if g.get('type')=='sphere' else abs(r[0])@size
        edge=max(edge,(center+rotation@pos)[0]+ext)
    return round(float((MOUTH_X-edge)*1000),2)

old=InspectionPolicy._is_extracted
events=[]
def inspect(p,pose):
    okay=old(p,pose)
    if okay:
        events.append(dict(t=round(float(p.clock),3), source=p.source_slot+1,
            observed_rear_edge_clearance_mm=envelope(pose[0],pose[1],p.part_type),
            observed_origin_mm=np.round(1000*pose[0],2).tolist(), threshold_travel_mm=round(float(1000*(p.initial_object[0]-pose[0][0])),2)))
    return okay
InspectionPolicy._is_extracted=inspect
out={}
for case in (Path(x) for x in sys.argv[1:]):
    events.clear();result=replay(case)
    m=mujoco.MjModel.from_xml_path(str(case/'scene.xml'));d=mujoco.MjData(m)
    with np.load(case/'trajectory.npz') as trace:
        for e in events:
            i=int(np.argmin(abs(trace['time']-e['t'])))
            d.qpos[:]=trace['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d)
            b=m.body(f"part_{e['source']:02d}").id
            e['scored_rear_edge_clearance_mm']=envelope(d.xpos[b],d.xmat[b].reshape(3,3),'back_door_finisher')
            e['scored_origin_mm']=np.round(d.xpos[b]*1000,2).tolist()
    out[case.name]=dict(matching_replay=result['passed'],events=list(events),mouth_x_m=MOUTH_X)
    print(case.name,out[case.name],flush=True)
(Path(__file__).resolve().parent/'source-clearance.json').write_text(json.dumps(out,indent=2)+'\n')
