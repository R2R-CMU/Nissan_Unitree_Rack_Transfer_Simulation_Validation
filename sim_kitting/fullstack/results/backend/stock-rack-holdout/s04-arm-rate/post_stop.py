"""Independently check a physically falling part after the robot requests help."""
import json
import sys
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.factory_cycle import factory_engine
folder=Path(sys.argv[1]);work=json.loads((folder/'work-order.json').read_text())
job=OnboardJob(orders=[(o['source'],o['target']) for o in work['orders']],seed=0,sensor_profile=work['profile'],
               gait=work['gait'],models=HERE/'.sonic-models',**policy_options())
m,d=job.model,job.data;m.opt.timestep=.004;job.upper[:]=False
z=np.load(folder/'trajectory.npz');b=np.load(folder/'robot-bus.npz')
for key in ('qpos','qvel','ctrl'):getattr(d,key)[:]=z[key][-1]
for key,col in [('targetq','command'),('kp','kp'),('kd','kd')]:getattr(job,key)[:]=b[col][-1]
d.time=z['time'][-1];mujoco.mj_forward(m,d);engine=factory_engine(job)
body=m.body('part_04').id;floor=m.geom('floor').id
def read():
    geoms=d.contact.geom[:d.ncon];hits=m.geom_bodyid[geoms]==body
    valid=hits.any(axis=1)&(d.contact.dist[:d.ncon]<=.0005)
    other=np.where(hits[valid,0],geoms[valid,1],geoms[valid,0])
    return dict(t=round(float(d.time),3),part_z_m=round(float(d.xpos[body,2]),3),
                floor=bool(floor in other),contact_bodies=sorted({m.body(int(m.geom_bodyid[g])).name for g in other}))
first=read();first_floor=None
for i in range(50):
    engine.control_cycle(job)
    row=read()
    if row['floor'] and first_floor is None:first_floor=row
result={'full_source_run':folder.name,'scope':'One second of independent MuJoCo Warp after manually restoring the recorded terminal plant, holding its final motor targets. Outside the official trial interval. Solver warmstart was not archived.','original_last':first,'first_floor':first_floor,'final':row}
Path(sys.argv[2]).write_text(json.dumps(result,indent=2)+'\n')
job.close()
