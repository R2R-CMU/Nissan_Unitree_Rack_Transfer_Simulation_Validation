"""Compare seeded control and joint-state replay over a full second of contact simulation."""
import hashlib,json,sys,time
from pathlib import Path
import numpy as np
import mujoco_warp as mjw
from mujoco_warp._src.io import override_model
from sim_kitting.fullstack.compact_job import CompactJob
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.sonic_transfer import AisleSonic
from sim_kitting.fullstack import sonic
put=mjw.put_model
mask=0
def ordered(*args,**kwargs):
    model=put(*args,**kwargs)
    override_model(model,{'opt.deterministic':mask})
    return model
mjw.put_model=ordered
out=Path(sys.argv[1]);out.mkdir(exist_ok=True)
for mask in map(int,sys.argv[2:]):
 poses=[]
 for rep in range(2):
  job=CompactJob(count=1,units_per_family=5,orders=[(7,7)],seed=0)
  job.model.opt.timestep=.004;engine=factory_engine(job);job.step_fn=engine;tracker=AisleSonic(job,sonic.HERE/'.sonic-models')
  q=[];lat=[]
  for i in range(50):
   while live_orders_active():time.sleep(.3)
   before=time.monotonic();job.step();lat.append(time.monotonic()-before);q.append(job.data.qpos.copy())
  job.nav.close();poses.append(np.asarray(q))
  np.save(out/f'mask{mask}-repeat{rep+1}.npy', poses[-1])
  record=dict(mask=mask,repeat=rep+1,scene='S08 to D08 fully stocked center order, one second walking toward source',seed=0,steps=engine.steps,sim_s=float(job.data.time),wall_s=sum(lat),control_p50_ms=float(np.median(lat)*1000),control_p95_ms=float(np.percentile(lat,95)*1000),warm_rtf=(job.data.time-.02)/sum(lat[1:]),sha256=hashlib.sha256(poses[-1].tobytes()).hexdigest())
  (out/f'mask{mask}-repeat{rep+1}.json').write_text(json.dumps(record,indent=2)+'\n');print(record,flush=True)
 delta=np.abs(poses[0]-poses[1]);nonzero=np.where(np.any(delta>0,axis=1))[0]
 cmp=dict(mask=mask,same_joint_states=bool(np.array_equal(*poses)),max_qpos_abs=float(delta.max()),first_different_frame=int(nonzero[0]) if len(nonzero) else None)
 (out/f'mask{mask}-pair.json').write_text(json.dumps(cmp,indent=2)+'\n');print(cmp,flush=True)
