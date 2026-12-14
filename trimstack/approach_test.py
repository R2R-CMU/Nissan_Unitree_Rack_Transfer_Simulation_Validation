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
from .motion import observe_qpos


def control(pipe,root,weights,align,slot):
    if align:
        from .approach_align import AlignedApproach
        agent=AlignedApproach(root,slot,weights)
    else:
        agent=Approach(root,slot,weights)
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
            spec=make_spec(root,slot,q,obs.t,obs.t)
            info['vision']=estimate(obs.rgb,obs.depth,spec)
            info['nom']=agent.nom.tolist()
        pipe.send((tau,stage,reason,info))
        if agent.ready or reason:
            break
    pipe.close()


def run(root,weights,out,x,y,yaw,seed,align=False,slot='S13'):
    out.mkdir(parents=True,exist_ok=False)
    goal=observe_qpos(root,slot)
    m=mj.MjModel.from_xml_path(str(root/'g1_free.xml'))
    d=mj.MjData(m)
    d.qpos[:50]=start_qpos(root,x,y,yaw)
    # Evaluator-side fixture contact: any robot geom touching a rack or cart geom.
    fixture=np.isin(m.geom_bodyid,[m.body(n).id for n in ('source_cart','target_cart')])
    robot=m.body_rootid[m.geom_bodyid]==m.body('pelvis').id
    fixture_steps=0;fixture_names=set()
    mj.mj_forward(m,d)
    parent,child=mp.get_context('spawn').Pipe()
    proc=mp.get_context('spawn').Process(target=control,args=(child,root,weights,align,slot))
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
            g=d.contact.geom
            hit=g[(robot[g[:,0]]&fixture[g[:,1]])|(robot[g[:,1]]&fixture[g[:,0]])]
            if len(hit):
                fixture_steps+=1
                fixture_names.update(m.geom(int(a if not robot[a] else b)).name for a,b in hit)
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
    err=[float(d.qpos[0]-goal[0]),float(d.qpos[1]-goal[1]),float(np.arctan2(Rs[-1,1,0],Rs[-1,0,0]))]
    drift=float(np.linalg.norm(frames[-1,:2]-frames[-26,:2]))
    accepted=status[-1].get('vision',{}).get('ok',False)
    passed=bool(not reason and accepted and invalid==0 and tilt<25 and drift<.04 and
                np.max(np.abs(err[:2]))<.075 and abs(err[2])<.16 and d.warning.number.sum()==0)
    (out/'observations.json').write_text(json.dumps(status))
    result=dict(passed=passed,slot=slot,goal=goal[:3].tolist(),initial=[x,y,yaw],seed=seed,
                walk_fixture_contact_steps=fixture_steps,walk_fixture_contacts=sorted(fixture_names),wall_s=wall,sim_s=float(d.time),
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
    p.add_argument('--slot',default='S13')
    p.add_argument('--pose',nargs=3,type=float,default=None,help='start x y yaw; default is 0.94 m behind the dock, on its line')
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--align',action='store_true')
    a=p.parse_args()
    goal=observe_qpos(a.root,a.slot)
    pose=a.pose if a.pose is not None else [goal[0]-.94,goal[1],0.]
    run(a.root,a.weights,a.out,*pose,a.seed,a.align,a.slot)

