"""Run a docked, sensor-driven manipulation trial. Only the evaluator accesses truth."""
import argparse, sys, os, json, hashlib, time, re, subprocess, multiprocessing as mp
from pathlib import Path
from tempfile import TemporaryDirectory
from .sensor_contract import design_tree, public_job, validate
from .hand_audit import HandAudit
import cv2, numpy as np, mujoco as mj
from .job import ROOT,STORE,read,save,utc,sha,Inventory,revision
from .policy import Sample,run_policy,dock_qpos,RELOOK,settings_for
from .motion import INDEX_CLEAR_M
OBS_ONLY=os.environ.get('TRIM_OBS_ONLY','0')=='1'   # dev scans only: stop after the first registered observation

def scene_for(slot,profile,stock):
    if stock and profile!='standard':raise ValueError('Use standard contacts for a full rack')
    if stock:return (ROOT/'g1_free.xml').read_text()
    sys.path.insert(0,str(ROOT/'tools'))
    from build import make,with_fine_contacts
    sc=read(ROOT/'scene.json')
    if profile=='fine':sc=with_fine_contacts(sc)
    return make(sc,[next(p for p in sc['placements'] if p['slot']==slot)],'free')

def model(xml):
    # Only the asset search path changes. MJCF names and coordinates are unchanged.
    return mj.MjModel.from_xml_string(xml.replace('meshdir="."',f'meshdir="{ROOT}"'))

def capture(renderer,d):
    frame_s=round(float(d.time),6)
    renderer.update_scene(d,camera='g1_head_rgb')
    rgb=renderer.render().copy()
    renderer.enable_depth_rendering()
    try:depth=renderer.render().copy()
    finally:renderer.disable_depth_rendering()
    return rgb,depth,frame_s

def encode_jpeg(path,rgb):
    tmp=path.with_suffix('.tmp.jpg')
    if not cv2.imwrite(str(tmp),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)):raise IOError(str(path))
    tmp.replace(path)

def closure_outcome(closure,closure_max,hold_reached):
    """Evaluator-only closure fields. Drift is wrist-relative, measured from the last grip-closure tick.
    The closure screen is reported, not part of the retention pass rule (Amendment 1 and 6)."""
    return dict(closure_end_mm=round(closure[0],3),closure_end_deg=round(closure[1],3),
        closure_max_mm=round(closure_max[0],3),closure_max_deg=round(closure_max[1],3),
        closure_screen=bool(hold_reached and closure[0]<=5. and closure[1]<=3.))

TACTILE_PADS=('right_hand_index_1_link','right_hand_thumb_2_link')
TACTILE_LATENCY_TICKS=20      # 20 ms transport delay
TACTILE_NOISE_N=0.10          # 1 sigma Gaussian sensor noise per pad (N), modelled, not simulator noise
TACTILE_QUANT_N=0.05          # quantization step (N)
TACTILE_MAX_N=500.
TACTILE_BIAS_STEP_N=0.0005    # slow bias drift per tick (random walk, N)
TACTILE_BIAS_MAX_N=0.10       # bias drift bound (N)

def pad_normal_forces(m,d,pad_bodies):
    """Sum of the normal contact force on each distal pad. A pad reports one scalar; it sees no part ID or position."""
    out=np.zeros(2)
    g=d.contact.geom
    if not len(g): return out
    f=np.zeros(6)
    for i,(a,b) in enumerate(g):
        bodies={m.geom_bodyid[a],m.geom_bodyid[b]}
        for pad_index,pad_body in enumerate(pad_bodies):
            if pad_body in bodies:  # every contact on the pad, whatever the partner; counted once
                mj.mj_contactForce(m,d,i,f)
                out[pad_index]+=abs(f[0])
    return out

def tactile_reading(raw,rng,bias):
    """Modelled pad sensor: slow bias drift, Gaussian noise, quantization, clipping.

    Returns (reading, new_bias). The reading is the only tactile signal the controller gets.
    """
    bias=np.clip(bias+rng.normal(0.,TACTILE_BIAS_STEP_N,2),-TACTILE_BIAS_MAX_N,TACTILE_BIAS_MAX_N)
    value=raw+bias+rng.normal(0.,TACTILE_NOISE_N,2)
    value=np.clip(value,0.,TACTILE_MAX_N)
    return np.round(value/TACTILE_QUANT_N)*TACTILE_QUANT_N, bias

def simulate(folder,config,live=False):
    db=Inventory()
    order=db.next(config['slot'])
    slot=order['source']; pid=order['part']; seed=config['seed']
    walk=config.get('walk',False)
    if walk and (slot!='S13' or not config['stock'] or not config['depth']):
        raise ValueError('Walk-to-pick requires full stock, depth and S13')
    weights=os.environ['TRIM_MODELS'] if walk else None
    xml=scene_for(slot,config['profile'],config['stock'])
    m=model(xml);d=mj.MjData(m)
    assert m.nu==43 and m.opt.timestep==.001
    # 'stick' (impratio 50) suppresses soft-contact creep inside the friction cone.
    # Friction, geometry and mass are unchanged. The station serves 'stick' for validated
    # part1 slots (gate 1, Amendment 6); other trials keep the 'release' default.
    solver=config.get('solver','release')
    if solver=='stick':m.opt.impratio=50.
    elif solver!='release':raise ValueError('Unknown solver profile')
    shaft='part_'+slot if config['stock'] else 'part'
    body=m.body(shaft).id
    pts=np.fromfile(ROOT/db.byid[pid]['visual'],offset=84,dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])['v']
    from scipy.spatial import ConvexHull
    pts=np.unique(pts.reshape(-1,3),axis=0).astype(float)
    bounds=pts[ConvexHull(pts).vertices]
    libfile=STORE/'libraries'/(pid+'.json')
    lib=read(libfile)
    from .grasp_bench import hand_hash
    if hand_hash(ROOT)!=lib['hand_sha256']:raise ValueError('Wrong hand configuration')
    if lib['mesh_sha256']!=sha(ROOT/db.byid[pid]['visual']) or lib['part_id']!=pid:
        raise ValueError('Regenerate the library for this shape')
    (folder/'scene.xml').write_text(xml)
    save(folder/'order.json',dict(order=order,config=config,weights=sha(libfile),asset_manifest=sha(ROOT/'SHA256SUMS'),
         scene_sha=sha(folder/'scene.xml'),mujoco=mj.__version__,hardware=False,robot_docked=not walk,network_hashes={p.name:sha(p) for p in Path(weights).glob("*.onnx")} if weights else {},
         control_inputs=['joint positions','joint velocities','pelvis gyroscope','pelvis accelerometer','head RGB']+(['head optical depth'] if config['depth'] else []),
         joint_order=[m.joint(j).name for j in range(m.njnt)],camera_model='G1 nominal head, 42 degrees vertical, 960x540, simulated'))
    save(folder/'library.json',lib)
    # Reset poses only before physics starts. The randomization is hidden from the policy.
    if walk:
        from .approach import start_qpos
        d.qpos[:50]=start_qpos(ROOT,y=db.slots[slot]['pos'][1]+.32)
    else:d.qpos[:50]=dock_qpos(ROOT,slot)
    if seed:
        rng=np.random.default_rng(seed)
        if walk:
            d.qpos[:2]+=rng.uniform([-.075,-.03],[.075,.03])
            angle=rng.uniform(-.055,.055)
            d.qpos[3:7]=[np.cos(angle/2),0.,0.,np.sin(angle/2)]
        else:d.qpos[:2]+=rng.uniform(-.003,.003,2)
        for offset in range(50,m.nq,7):
            d.qpos[offset:offset+2]+=rng.uniform(-.002,.002,2)
            yaw=np.empty(4);mj.mju_axisAngle2Quat(yaw,np.array([0.,0.,1.]),rng.uniform(-.00872,.00872))
            mj.mju_mulQuat(d.qpos[offset+3:offset+7],yaw,d.qpos[offset+3:offset+7].copy())
    mj.mj_forward(m,d)
    step=mj.mj_step
    if config['backend']=='warp':
        from sim_kitting.fullstack.warp_backend import WarpStepper
        step=WarpStepper(m,d,device='cuda:0',nconmax=1440,njmax=3840)
    robot=m.body_rootid[m.geom_bodyid]==m.body('pelvis').id
    fixture=np.isin(m.geom_bodyid,[m.body(x+'_cart').id for x in ('source','target')])
    obj=m.geom_bodyid==body
    ctx=mp.get_context('spawn')
    settings=settings_for(config)
    a,b=ctx.Pipe()
    hands=HandAudit(m)
    public_order,public_library=public_job(order,lib)
    design=TemporaryDirectory(prefix='trim-design-')
    inputs=design_tree(ROOT,design.name)
    proc=ctx.Process(target=run_policy,args=(b,inputs,public_order,public_library,weights,settings))
    proc.start();b.close()
    times=[];frames=[];sensors=[];ctrl=[];phases=[];events=[];info={}
    stage='';effort=0;reason='';start=time.monotonic()
    s=dict(id=folder.name,order=order,state='running',phase='Starting',seconds=0.,evidence='Engineering trial',backend=config['backend'],start=utc())
    contacts=set();gaps=[];touch=False;support=True;poses=[];fingers=set()
    pad_bodies=[m.body(n).id for n in TACTILE_PADS]
    tact_rng=np.random.default_rng(90002+seed)
    tact_buf=[np.zeros(2) for _ in range(TACTILE_LATENCY_TICKS)]
    tact_bias=np.zeros(2)
    wrist_xyz=[];part_xyz=[];stages=[]  # evaluator-only per-tick positions for diagnosis
    contact_rows=[];contact_log=bool(config.get('contact_log',False))  # evaluator-only, default off
    ticks=[];captured=[]
    walking=walk
    observe_at=None if walk else 650
    recapture_at=None
    # Evaluator only: robot-to-fixture contact during the whole walk, before dock-ready too.
    walk_steps=0;walk_names=set();walk_first=None
    if walk:(folder/'docking').mkdir()
    continuous=longest=0;rear=np.inf;rear_history=[]
    hand=m.body('right_wrist_yaw_link').id
    ref=None;drift=angle=0.;lastdraw=None;turned=False;hold_reached=False
    refc=None;closure=None;closure_max=[0.,0.]
    held_ticks=0;opposed_ticks=0;min_clearance=1e3;min_height=1e3
    def event(phase):
        nonlocal stage
        stage=phase;events.append({'t':round(d.time,4),'phase':phase})
        s.update(phase=phase,events=events,seconds=round(d.time,3))
        save(folder/'state.json',s)
    def reply():
        if not a.poll(70):raise TimeoutError('Sensor process timed out')
        resp=a.recv()
        if isinstance(resp,dict):raise RuntimeError(resp['error'])
        return resp
    try:
        event('Initializing')
        assert reply()=='ready'
        with mj.Renderer(m,height=540,width=960,max_geom=max(5200,m.ngeom+250)) as renderer:
            start=time.monotonic()
            for k in range(34000 if walk else 22500):
                if not k%25:
                    status=(folder/'command').read_text().strip() if (folder/'command').exists() else 'run'
                    if status=='pause':
                        s['state']='paused';save(folder/'state.json',s)
                        while status=='pause':
                            time.sleep(.08);status=(folder/'command').read_text().strip()
                        s['state']='running'
                    if status=='stop':reason='Operator stopped simulation';break
                if k%40==0:
                    frames.append(d.qpos.copy());times.append(d.time);phases.append(stage)
                rgb=depth=frame_s=None
                if walking and k%100==0:
                    mj.mj_forward(m,d)
                    rgb,depth,frame_s=capture(renderer,d)
                    if seed:
                        depth+=rng.normal(0,.0006,depth.shape)
                        depth[rng.random(depth.shape)<.05]=0.
                    np.savez(folder/'docking'/f'{k:05d}.npz',depth=depth)
                    rgb=None
                if k==recapture_at:
                    event('Register second head image')
                    rgb,depth,frame_s=capture(renderer,d)
                    if not config['depth']:depth=None
                    np.savez_compressed(folder/f'recapture-{k:05d}.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                    if settings['relook']:
                        # Evaluator-only record of the simulator state at the capture tick. Never sent to the policy.
                        np.savez(folder/f'evaluator-qpos-{k:05d}.npz',qpos=d.qpos.copy())
                        recapture_at=None
                if settings['relook'] and k==observe_at:
                    np.savez(folder/f'evaluator-qpos-{k:05d}.npz',qpos=d.qpos.copy())
                if k==observe_at:
                    event('Register head image')
                    rgb,depth,frame_s=capture(renderer,d)
                    if not config['depth']:depth=None
                    np.savez_compressed(folder/'sensors.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                    encode_jpeg(folder/'head.jpg',rgb)
                    pose0=d.xpos[body].copy()
                if frame_s is not None:
                    ticks.append(k);captured.append(frame_s)
                tactile,tact_bias=tactile_reading(tact_buf.pop(0),tact_rng,tact_bias)
                sample=Sample(round(k*.001,6),d.qpos[7:50].copy(),d.qvel[6:49].copy(),
                          d.sensor('imu-pelvis-angular-velocity').data.copy(),d.sensor('imu-pelvis-linear-acceleration').data.copy(),rgb,depth,frame_s,tactile)
                validate(sample)
                sensors.append(np.concatenate([sample.joints,sample.rates,sample.gyro,sample.accel,sample.tactile]))
                a.send(sample)
                cmd,phase,effort,reason,packet=reply()
                if OBS_ONLY and not reason and packet is not None and packet.get('vision') and packet['vision'].get('ok'):
                    reason='observation only'
                if packet is not None and packet.get('recapture_request') and recapture_at is None:
                    recapture_at=k+1
                    with (folder/'navigation.jsonl').open('a') as log:print(json.dumps([k,'recapture_request']),file=log)
                if packet is not None and 'dock' in packet:
                    s.update(packet)
                    with (folder/'navigation.jsonl').open('a') as log:print(json.dumps([k,packet]),file=log)
                    if packet['dock']['ready']:
                        walking=False;observe_at=k+1
                elif packet is not None:
                    info=packet;s.update(info)
                    save(folder/'observation.json',info)
                if stage!=phase:event(phase)
                if not np.isfinite(cmd).all():raise FloatingPointError('Non-finite motor output')
                ctrl.append(cmd);d.ctrl[:]=cmd
                step(m,d)
                tact_buf.append(pad_normal_forces(m,d,pad_bodies))
                hands.observe(d.contact.geom,k)
                if walk and observe_at is None:
                    gw=d.contact.geom
                    hit=gw[(robot[gw[:,0]]&fixture[gw[:,1]])|(robot[gw[:,1]]&fixture[gw[:,0]])]
                    if len(hit):
                        walk_steps+=1
                        walk_first=round(d.time,4) if walk_first is None else walk_first
                        for pair in hit:
                            r_geom=pair[0] if robot[pair[0]] else pair[1]
                            f_geom=pair[1] if r_geom==pair[0] else pair[0]
                            walk_names.add(m.geom(int(f_geom)).name)
                if any(x.number for x in d.warning):raise RuntimeError('MuJoCo solver warning')
                if k==observe_at:
                    init_parts=d.qpos[50:].copy().reshape(-1,7)
                if observe_at is not None and k>=observe_at:
                    poses.append(d.xpos[body].copy()-pose0)
                    wrist_xyz.append(d.xpos[hand].copy());part_xyz.append(d.xpos[body].copy());stages.append(stage)
                    g=d.contact.geom
                    if contact_log and stage in ('align','guarded approach','close','check grip'):
                        for ga,gb in g[(obj[g[:,0]]|obj[g[:,1]])]:
                            contact_rows.append([k,stage,m.body(m.geom_bodyid[ga]).name,m.geom(int(ga)).name,m.body(m.geom_bodyid[gb]).name,m.geom(int(gb)).name])
                    support=bool((obj[g[:,0]] & fixture[g[:,1]] | obj[g[:,1]] & fixture[g[:,0]]).any())
                    touch=bool((obj[g[:,0]] & robot[g[:,1]] | obj[g[:,1]] & robot[g[:,0]]).any())
                    digits=set()
                    for side,other in [(0,1),(1,0)]:
                        hit=g[robot[g[:,side]] & fixture[g[:,other]]]
                        contacts.update(m.geom(int(i)).name for i in hit[:,other])
                        hit=g[robot[g[:,side]] & obj[g[:,other]]]
                        digits.update(m.body(m.geom_bodyid[i]).name for i in hit[:,side])
                    fingers.update(digits)
                    opposed=hands.opposed(digits)
                    gaps.append([touch,support])
                    rear=float((bounds@d.xmat[body,:3]).max()+d.xpos[body,0])
                    rear_history.append(rear)
                    continuous=continuous+1 if opposed and not support and rear<-.01 else 0
                    longest=max(longest,continuous)
                    if stage=='withdraw':lastdraw=-float(poses[-1][0])*1000
                    # Evaluator-only: wrist-relative drift from the last grip-closure tick.
                    w=d.xmat[hand].reshape(3,3)
                    if stage in ('close','check grip'):
                        refc=(w.T@(d.xpos[body]-d.xpos[hand]),w.T@d.xmat[body].reshape(3,3))
                    elif refc is not None:
                        cp=w.T@(d.xpos[body]-d.xpos[hand]); cr=w.T@d.xmat[body].reshape(3,3)
                        cd=float(np.linalg.norm(cp-refc[0])*1000)
                        ca=float(np.degrees(np.arccos(np.clip((np.trace(refc[1].T@cr)-1)*.5,-1,1))))
                        closure=(cd,ca)
                        closure_max=[max(closure_max[0],cd),max(closure_max[1],ca)]
                    if stage=='turn trim downward':turned=True
                    if stage=='hold for visual check':hold_reached=True
                    if turned:
                        min_clearance=min(min_clearance,-rear)
                        low=float((bounds@d.xmat[body,6:9]).min()+d.xpos[body,2])
                        min_height=min(min_height,low)
                    if turned and stage=='hold for visual check':
                        held_ticks+=1;opposed_ticks+=int(opposed and not support)
                        w=d.xmat[hand].reshape(3,3)
                        pos=w.T@(d.xpos[body]-d.xpos[hand])
                        rot=w.T@d.xmat[body].reshape(3,3)
                        if ref is None:ref=(pos.copy(),rot.copy())
                        drift=max(drift,float(np.linalg.norm(pos-ref[0])*1000))
                        angle=max(angle,float(np.degrees(np.arccos(np.clip((np.trace(ref[1].T@rot)-1)*.5,-1,1)))))
                if live and (k%80==0 or reason):
                    for name in dict.fromkeys(['overview', (folder/'camera').read_text().strip() if (folder/'camera').exists() else 'source']):
                        if name not in ('overview','g1_head_rgb','source','destination','aisle','follow','grip'):continue
                        from .replay import view
                        encode_jpeg(folder/(name+'.jpg'),view(renderer,m,d,name))
                    s.update(seconds=round(d.time,3),effort=round(effort,4));save(folder/'state.json',s)
                if reason:break
            else:reason='Trial timeout'
            end_rgb,end_depth,end_s=capture(renderer,d)
            encode_jpeg(folder/'end.jpg',end_rgb)
            if reason=='visual lift confirmation required' and config['depth']:
                event('Check extraction')
                terminal=Sample(round((k+1)*.001,6),d.qpos[7:50].copy(),d.qvel[6:49].copy(),
                    d.sensor('imu-pelvis-angular-velocity').data.copy(),d.sensor('imu-pelvis-linear-acceleration').data.copy(),end_rgb,end_depth,end_s,tactile_reading(tact_buf.pop(0),tact_rng,tact_bias)[0])
                validate(terminal)
                np.savez(folder/'terminal.npz',t=terminal.t,frame_s=end_s,
                         sensors=np.concatenate([terminal.joints,terminal.rates,terminal.gyro,terminal.accel,terminal.tactile]))
                a.send(terminal)
                _,_,_,reason,info=reply()
                s.update(info);save(folder/'exit.json',info)
            np.savez_compressed(folder/'end_sensor.npz',rgb=end_rgb,**({'depth':end_depth} if config['depth'] else {}))
    finally:
        try:a.send(None)
        except (EOFError,BrokenPipeError,ConnectionResetError):pass
        a.close();proc.join(4)
        if proc.is_alive():proc.terminate();proc.join()
        design.cleanup()
        if frames:
            np.savez(folder/'frames.npz',ticks=np.asarray(ticks,dtype=np.int64),frame_s=np.asarray(captured,dtype=float))
            np.savez_compressed(folder/'trajectory.npz',qpos=frames,time=times,phase=phases,fps=25,final_qpos=d.qpos)
            np.savez_compressed(folder/'bus.npz',sensors=sensors,ctrl=ctrl,dt=.001)
            if contact_log:save(folder/'contacts.json',contact_rows)
            np.savez_compressed(folder/'evaluation.npz',delta=poses,contact=gaps,rear_m=rear_history,wrist=np.asarray(wrist_xyz,dtype=float).reshape(-1,3),part=np.asarray(part_xyz,dtype=float).reshape(-1,3),stage=np.asarray(stages,dtype=str))
    outcome={'passed_transfer':False,'kpi_eligible':False,'stop':reason,'fixture_hits':sorted(contacts),'contact_links':sorted(fingers),
        'peak_lift_mm':round(1000*float(np.max(np.asarray(poses)[:,2])),2) if poses else 0.,
        'final_pull_mm':round(-1000*float(poses[-1][0]),2) if poses else 0.,
        'final_touch':touch,'supported_by_rack':support,'sim_seconds':round(float(d.time),4),'wall_seconds':round(time.monotonic()-start,3),
        'solver_warnings':sum(int(x.number) for x in d.warning)}
    outcome.update(hands.report())
    from .motion import PRESHAPE_INDEX_FRAC
    outcome['preshape_index_frac']=PRESHAPE_INDEX_FRAC  # nonzero means a dev pre-flex run, never a gate run
    if walk:outcome.update(walk_fixture_contact_steps=walk_steps,walk_fixture_contacts=sorted(walk_names),walk_first_fixture_contact_s=walk_first)
    if config['backend']=='warp':outcome.update(peak_contacts=step.max_contacts,peak_constraints=step.max_constraints)
    if poses:
        idle=np.arange(len(init_parts))!=(int(slot[1:])-1 if config['stock'] else 0)
        shifts=np.linalg.norm((d.qpos[50:].reshape(-1,7)-init_parts)[idle,:3],axis=1)
        outcome.update(peak_control_nm=round(float(np.abs(ctrl).max()),3),
            rack_free_hold_ms=continuous,longest_free_hold_ms=longest,final_rear_mm=round(rear*1000,2),
            clear_and_held=bool(continuous>=500 and hands.clean and not contacts and reason not in ('Trial timeout','Operator stopped simulation')),
            neighbor_drift_mm=round(float(shifts.max(initial=0)*1000),3),
            held_without_rack_ms=sum(int(t and not r) for t,r in gaps),
            **({'exit_check':info['exit_check']} if 'exit_check' in info else {}))
    if lastdraw is not None:outcome['withdraw_mm']=round(lastdraw,2)
    if closure is not None:outcome.update(closure_outcome(closure,closure_max,hold_reached))
    if turned:
        outcome.update(extended_hold=True,hold_ms=held_ticks,opposed_ms=opposed_ticks,
            grip_drift_mm=round(drift,3),grip_angle_deg=round(angle,3),
            min_floor_clearance_mm=round(min_height*1000,2),min_front_clearance_mm=round(min_clearance*1000,2),
            retention_screen=bool(held_ticks>=6998 and continuous>=6998 and hands.clean and not contacts and
                min_clearance>.01 and min_height>.05 and drift<=5. and angle<=3.))
    if info.get('estimated_pose') is not None:
        outcome['pose_error_mm']=round(1000*float(np.linalg.norm(np.asarray(info['estimated_pose'])[:3,3]-pose0)),3)
    save(folder/'audit.json',outcome)
    s.update(seconds=outcome['sim_seconds'],reason=reason,audit=outcome,state='stopped' if 'Operator' in reason else 'review',end=utc())
    save(folder/'state.json',s)
    print(folder.name,json.dumps(outcome),flush=True)

def run(folder,config,live=False):
    folder.mkdir(parents=True,exist_ok=True)
    # Always record the effective policy settings, so a replay never depends on the replayer's env.
    config=dict(config,**({'relook':True,'relook_max':2} if RELOOK and 'relook' not in config else {}))
    config=dict(config,revision=revision(),**settings_for(config),
                source={f.name:sha(f) for f in Path(__file__).parent.glob('*.py')})
    save(folder/'config.json',config)
    try:simulate(folder,config,live)
    except Exception as exc:
        path=folder/'state.json';s=read(path) if path.exists() else {'id':folder.name}
        s.update(state='error',reason=str(exc),end=utc());save(path,s)
        raise

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--slot',default='S19')
    p.add_argument('--backend',choices=['native','warp'],default='native')
    p.add_argument('--profile',choices=['standard','fine'],default='standard')
    p.add_argument('--solver',choices=['release','stick'],default='release')
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--stock',action='store_true')
    p.add_argument('--rgb',action='store_true')
    p.add_argument('--walk',action='store_true')
    p.add_argument('--live',action='store_true')
    p.add_argument('--contact-log',action='store_true')
    p.add_argument('--id',required=True)
    a=p.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]{1,65}',a.id):p.error('bad id')
    folder=STORE/a.id
    folder.mkdir(parents=True,exist_ok=False)
    run(folder,dict(slot=a.slot,backend=a.backend,seed=a.seed,depth=not a.rgb,profile=a.profile,stock=a.stock,walk=a.walk,**({'solver':a.solver} if a.solver!='release' else {}),**({'contact_log':True} if a.contact_log else {})),a.live)
