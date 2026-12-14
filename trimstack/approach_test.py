"""Closed-loop local approach in a free 30-part cell. No physical robot connection."""
import argparse
import json
import multiprocessing as mp
from pathlib import Path
from time import perf_counter
import mujoco as mj
import numpy as np
from .approach import Approach, start_qpos
from .policy import Sample
from .vision import estimate, make_spec
from .unloaded import _score, sonic


def control(pipe,root,weights,align):
    if align:
        from .approach_align import AlignedApproach
        agent=AlignedApproach(root,'S13',weights)
    else:
        agent=Approach(root,'S13',weights)
    pipe.send('ready')
    while True:
        try:
            obs=pipe.recv()
        except EOFError:
            break
        if obs is None:
            break
        tau,stage,effort,reason,info=agent.tick(obs)
        if agent.ready:
            q=agent.nom.copy()
            q[7:]=obs.joints
            spec=make_spec(root,'S13',q,obs.t,obs.t)
            info['vision']=estimate(obs.rgb,obs.depth,spec)
            info['nom']=agent.nom.tolist()
        pipe.send((tau,stage,reason,info))
        if agent.ready or reason:
            break
    pipe.close()


def run(root,weights,out,x,y,yaw,seed,align=False):
    out.mkdir(parents=True,exist_ok=False)
    m=mj.MjModel.from_xml_path(str(root/'g1_free.xml'))
    d=mj.MjData(m)
    d.qpos[:50]=start_qpos(root,x,y,yaw)
    mj.mj_forward(m,d)
    parent,child=mp.get_context('spawn').Pipe()
    proc=mp.get_context('spawn').Process(target=control,args=(child,root,weights,align))
    proc.start()
    child.close()
    assert parent.recv()=='ready'
    frames=[]; actions=[]; sensors=[]; depths=[]; events=[]; status=[]
    rng=np.random.default_rng(seed)
    invalid=0
    reason=''
    with mj.Renderer(m,width=480,height=270,max_geom=8000) as cam:
        tic=perf_counter()
        for i in range(12500):
            rgb=depth=None
            if i%100==0:
                mj.mj_forward(m,d)
                cam.update_scene(d,camera="g1_head_rgb")
                cam.enable_depth_rendering()
                depth=cam.render()
                cam.disable_depth_rendering()
                rgb=cam.render()
                if seed:
                    depth+=rng.normal(0,.0006,depth.shape)
                    depth[rng.random(depth.shape)<.05]=0.
                depths.append(depth.copy())
            obs=Sample(i*.001,d.qpos[7:50].copy(),d.qvel[6:49].copy(),
                       d.sensor('imu-pelvis-angular-velocity').data.copy(),
                       d.sensor('imu-pelvis-linear-acceleration').data.copy(),rgb,depth,i*.001 if depth is not None else None)
            parent.send(obs)
            tau,phase,reason,info=parent.recv()
            if info is not None:
                status.append(info)
            if not events or events[-1][1]!=phase:
                events.append([obs.t,phase])
                print(obs.t,phase,d.qpos[:3],flush=True)
            if i%20==0:
                frames.append(d.qpos.copy())
                invalid += int(_score(m,d)[1])
            if reason or (info is not None and info['ready']):
                break
            d.ctrl[:]=tau
            actions.append(tau.copy())
            sensors.append(np.r_[obs.joints,obs.rates,obs.gyro,obs.accel])
            mj.mj_step(m,d)
        else:
            parent.send(None)
            reason='timeout'
        wall=perf_counter()-tic
    proc.join(timeout=4)
    parent.close()
    if proc.exitcode != 0:
        raise RuntimeError('controller exited unexpectedly')
    frames=np.array(frames)
    np.savez_compressed(out/'trace.npz',qpos=frames,torques=actions,sensors=sensors,depth=depths)
    Rs=np.array([sonic.rotation(q[3:7]) for q in frames])
    tilt=float(np.degrees(np.arccos(np.clip(Rs[:,2,2],-1.,1.))).max())
    err=[float(d.qpos[0]+.51),float(d.qpos[1]-1.2725),float(np.arctan2(Rs[-1,1,0],Rs[-1,0,0]))]
    drift=float(np.linalg.norm(frames[-1,:2]-frames[-26,:2]))
    accepted=status[-1].get('vision',{}).get('ok',False)
    passed=bool(not reason and accepted and invalid==0 and tilt<25 and drift<.04 and
                np.max(np.abs(err[:2]))<.075 and abs(err[2])<.16 and d.warning.number.sum()==0)
    (out/'observations.json').write_text(json.dumps(status))
    result=dict(passed=passed,initial=[x,y,yaw],seed=seed,wall_s=wall,sim_s=float(d.time),
                rtf=d.time/wall,final_position=d.qpos[:3].tolist(),final_error_xyyaw=err,
                drift_m=drift,peak_tilt_deg=tilt,unexpected_contacts_at_50hz=invalid,
                warnings=int(d.warning.number.sum()),trace_sha256=sonic.file_sha256(out/'trace.npz'),
                code_sha256=sonic.file_sha256(Path(__file__).with_name('approach_align.py' if align else 'approach.py')),
                reason=reason,events=events,last=status[-1])
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result),flush=True)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--weights',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--pose',nargs=3,type=float,default=[-1.45,1.2725,0.])
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--align',action='store_true')
    a=p.parse_args()
    run(a.root,a.weights,a.out,*a.pose,a.seed,a.align)

