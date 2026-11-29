"""Run genuine cold-started GPU physics with an identical recorded actuator input."""
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
import numpy as np
import mujoco
import mujoco_warp as mjw
import warp as wp
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_trials import HERE, SEQUENCE, TARGETS, policy_options, randomize_world

study=Path(__file__).resolve().parent
plan=json.loads((study/"protocol.json").read_text())
label=sys.argv[1]
assert label in plan["runs"] + json.loads((study/"awake-protocol.json").read_text())["runs"]
force=label.startswith("all-")
source=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"/plan["source"]
score=json.loads((source/"onboard-score.json").read_text())
job=OnboardJob(orders=list(zip(SEQUENCE,TARGETS)),sensor_profile=score["profile"],seed=0,fixture_set="pilot",gait="sonic-aisle",
               models=HERE/".sonic-models",**policy_options())
randomize_world(job,score["seed"])
job.model.opt.timestep=.004
job.upper=np.zeros(job.model.nu,dtype=bool)
original=mjw.put_model
def configured(*args,**kwargs):
    m=original(*args,**kwargs)
    assert int(m.opt.deterministic)==int(mjw.DeterminismType.NONE)
    if force:
        m.opt.deterministic=mjw.DeterminismType.ALL
    if label.startswith("all-awake"):
        m.opt.enableflags &= ~int(mujoco.mjtEnableBit.mjENBL_SLEEP)
        m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ISLAND)
    return m

start=time.perf_counter()
with patch.object(mjw,"put_model",configured):
    engine=factory_engine(job)
setup=time.perf_counter()-start
with np.load(source/"robot-bus.npz") as data:
    drive={k:data[k][:plan["ticks"]].copy() for k in ("command","kp","kd")}
with np.load(source/"trajectory.npz") as data:
    original_state={k:data[k][0] for k in ("qpos","qvel")}
# Saved trajectories use float32. The engine cold start is identical at that precision.
for key,original_values in original_state.items():
    assert np.array_equal(np.asarray(getattr(job.data,key),dtype=original_values.dtype),original_values),key
values={k:[] for k in ("qpos","qvel","ctrl")}
def save():
    for k in values: values[k].append(getattr(job.data,k).copy())
save()
seconds=0.
overflow=0
contacts=0
for i in range(plan["ticks"]):
    while live_orders_active():time.sleep(.25)
    job.targetq[:]=drive["command"][i]
    job.kp[:]=drive["kp"][i]
    job.kd[:]=drive["kd"][i]
    begin=time.perf_counter()
    engine.control_cycle(job)
    seconds+=time.perf_counter()-begin
    overflow|=int(engine.data.overflow.numpy()[0])
    contacts+=int(engine.data.nacon.numpy().ravel()[0]>0)
    save()
assert contacts>0 and not overflow
signature=lambda a: hashlib.sha256(a.tobytes()).hexdigest()
fields={k:np.asarray(v) for k,v in values.items()}
for x in fields.values():assert np.isfinite(x).all()
np.savez_compressed(study/(label+".npz"),**fields)
info=dict(label=label,device=engine.device.name,mode=int(engine.model.opt.deterministic),
          sleep=bool(engine.model.opt.enableflags & int(mujoco.mjtEnableBit.mjENBL_SLEEP)),
          islands=not bool(engine.model.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_ISLAND)),
          inputs={k:signature(v) for k,v in drive.items()},initial={k:signature(v[0]) for k,v in fields.items()},
          traces={k:signature(v) for k,v in fields.items()},steps=engine.steps,ticks=plan["ticks"],
          simulated_seconds=float(job.data.time),step_wall_s=seconds,setup_s=setup,
          contact_ticks=contacts,max_contacts=engine.max_contacts,max_constraints=engine.max_constraints,
          overflow=overflow,warp=wp.__version__,mujoco_warp=importlib.metadata.version("mujoco-warp"),mujoco=mujoco.__version__)
(study/(label+".json")).write_text(json.dumps(info,indent=2)+"\n")
job.close()
print(label,info["traces"],flush=True)
