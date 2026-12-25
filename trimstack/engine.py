"""Run a docked, sensor-driven manipulation trial. Only the evaluator accesses truth."""
import argparse, sys, os, json, hashlib, time, re, subprocess, multiprocessing as mp
from pathlib import Path
from tempfile import TemporaryDirectory
from .sensor_contract import design_tree, public_job, validate
from .hand_audit import HandAudit
import cv2, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation
from .job import ROOT,STORE,read,save,utc,sha,Inventory,revision
from .policy import Sample,run_policy,dock_qpos,RELOOK,settings_for
from .inhand import CAMERAS,GATE
from .inhand_calibration import load_calibration,check_calibration
from .inhand_study import build_wrist_root
from .motion import TURN_PROFILES
from .left_rest import maybe_hold, from_env as _left_rest_env  # left shoulder roll hold; the run config records it
from .carry_eval import CarryEval
from .char_schedule import parse as parse_char
from .char_eval import CharEval
OBS_ONLY=os.environ.get('TRIM_OBS_ONLY','0')=='1'   # dev scans only: stop after the first registered observation

def scene_for(slot,profile,stock,root=ROOT):
    if stock and profile!='standard':raise ValueError('Use standard contacts for a full rack')
    if stock:return (Path(root)/'g1_free.xml').read_text()
    sys.path.insert(0,str(ROOT/'tools'))
    from build import make,with_fine_contacts
    sc=read(ROOT/'scene.json')
    if profile=='fine':sc=with_fine_contacts(sc)
    return make(sc,[next(p for p in sc['placements'] if p['slot']==slot)],'free')

NOSLIP_EXP=int(os.environ.get('TRIM_EXP_NOSLIP','0') or 0)     # solver experiment only (default off)
SOLVER_ITER_EXP=int(os.environ.get('TRIM_EXP_ITER','0') or 0)   # solver experiment only (default off)
if NOSLIP_EXP or SOLVER_ITER_EXP:print(f'WARNING solver experiment active: noslip_iterations={NOSLIP_EXP} iterations={SOLVER_ITER_EXP}',file=sys.stderr)

def model(xml):
    # Only the asset search path changes. MJCF names and coordinates are unchanged.
    m=mj.MjModel.from_xml_string(xml.replace('meshdir="."',f'meshdir="{ROOT}"'))
    if NOSLIP_EXP>0:m.opt.noslip_iterations=NOSLIP_EXP
    if SOLVER_ITER_EXP>0:m.opt.iterations=SOLVER_ITER_EXP
    return m

def capture_depth(renderer,d,cam):
    """Depth-only frame for the in-hand estimate. Same clock convention as capture()."""
    frame_s=round(float(d.time),6)
    renderer.update_scene(d,camera=cam)
    renderer.enable_depth_rendering()
    try:depth=renderer.render().copy()
    finally:renderer.disable_depth_rendering()
    return depth,frame_s

def hold_noise(depth,rng):
    """Same depth model as the walk frames: 0.6 mm sigma and 5 percent dropout. Declared in Amendment 4."""
    depth=depth+rng.normal(0,.0006,depth.shape).astype(np.float32)
    depth[rng.random(depth.shape)<.05]=0.
    return depth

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
    The closure screen is reported, not part of the retention pass rule (Amendment 1 and 6).
    The screen counts only when the hold was reached (Amendment 3, Task 5)."""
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

def place_begin_truth(d,m,k,policy_record):
    """Evaluation only (never sent to the policy): the pelvis pose in the destination rack body frame at the tick of the
    policy's place-begin record. Returns the policy's record next to the truth, for the comparison."""
    rack=m.body(m.geom_bodyid[m.geom('target_row1_shelf').id]).id
    Tr=np.eye(4);Tr[:3,:3]=d.xmat[rack].reshape(3,3);Tr[:3,3]=d.xpos[rack]
    Tp=np.eye(4);Tp[:3,:3]=Rotation.from_quat([d.qpos[4],d.qpos[5],d.qpos[6],d.qpos[3]]).as_matrix();Tp[:3,3]=d.qpos[0:3]
    R=np.linalg.inv(Tr)@Tp
    return dict(k=int(k),t=round(float(d.time),4),policy=policy_record,
                truth_in_rack=dict(x=round(float(R[0,3]),4),y=round(float(R[1,3]),4),z=round(float(R[2,3]),4),
                                   yaw_rad=round(float(np.arctan2(R[1,0],R[0,0])),5)),
                frame='body of geom target_row1_shelf (destination rack)')

def truth_in_hand(d,hand,part):
    """S0-16 harness truth: pose of the held part in the wrist frame, and the pelvis pose."""
    Tw=np.eye(4); Tw[:3,:3]=d.xmat[hand].reshape(3,3); Tw[:3,3]=d.xpos[hand]
    Tp=np.eye(4); Tp[:3,:3]=d.xmat[part].reshape(3,3); Tp[:3,3]=d.xpos[part]
    return dict(W=np.linalg.inv(Tw)@Tp, pelvis_pos=d.qpos[0:3].copy(), pelvis_quat=d.qpos[3:7].copy())

def hold_error(est,truth):
    """Evaluator-only comparison of a wrist-to-part estimate with the simulator truth at the same frame."""
    if not est['ok'] or est.get('T_wrist_part') is None:return None
    Te=np.asarray(est['T_wrist_part'],float)
    return dict(err_mm=round(float(np.linalg.norm(Te[:3,3]-np.asarray(truth['truth_t']))*1000),4),
                err_deg=round(float(np.degrees(np.linalg.norm(Rotation.from_matrix(Te[:3,:3].T@np.asarray(truth['truth_R'])).as_rotvec()))),4))

def wrist_result(folder,hold_records,hold_truth,hold_issued):
    """Evaluator-side result.json for the wrist configuration: raw and issued error against truth, per hold frame.
    Nothing here is read by the policy, and no command depends on it."""
    raw={r['k']:(r,t) for r,t in zip(hold_records,hold_truth)}
    issued={h['k']:h for h in hold_issued}
    rows=[]
    for k in sorted(raw):
        r,t=raw[k]; i=issued.get(k)
        rows.append(dict(k=k,t=t['t'],raw_ok=r['in_hand']['ok'],raw_reason=r['in_hand']['reason'],
                         raw_err_mm=None if 'err_mm' not in t else t['err_mm'],raw_err_deg=None if 'err_deg' not in t else t['err_deg'],
                         issued=None if i is None or i['issued'] is None else True,
                         issued_err_mm=None if i is None or i['err'] is None else i['err']['err_mm'],
                         issued_err_deg=None if i is None or i['err'] is None else i['err']['err_deg']))
    def stats(vals):
        vals=[v for v in vals if v is not None]
        return dict(count=len(vals),median=round(float(np.median(vals)),4) if vals else None,max=round(float(np.max(vals)),4) if vals else None)
    ir=[x for x in rows if x['issued']]
    summary=dict(frames=len(rows),raw_accepted=sum(x['raw_ok'] for x in rows),
                 raw_refused_by_reason={k:sum(1 for x in rows if not x['raw_ok'] and x['raw_reason']==k) for k in sorted({x['raw_reason'] for x in rows if not x['raw_ok']})},
                 issued=len(ir),issued_out_of_gate=sum(1 for x in ir if x['issued_err_mm'] is not None and (x['issued_err_mm']>5. or x['issued_err_deg']>3.)),
                 raw_err_mm=stats([x['raw_err_mm'] for x in rows]),raw_err_deg=stats([x['raw_err_deg'] for x in rows]),
                 issued_err_mm=stats([x['issued_err_mm'] for x in ir]),issued_err_deg=stats([x['issued_err_deg'] for x in ir]))
    save(folder/'result.json',dict(scope='Evaluator-side truth comparison of the wrist in-hand path. Read-only: no command depends on it.',
                                   gate_mm=5.,gate_deg=3.,summary=summary,frames=rows))
    return summary

def check_forced_candidate(config,live,store):
    """Dev-only forcing of one library candidate (Amendment 3). Refused on the live path, the archive store,
    and any config that does not carry the declared diagnostic marker. Default is off."""
    if 'force_candidate' not in config:return
    if config.get('dev_diagnostic')!='amendment-3':raise ValueError('forced candidate needs dev_diagnostic=amendment-3')
    if live:raise ValueError('forced candidate refused on the live station path')
    archive=Path('/home/r2r/nissan-dec-runs').resolve(); st=Path(store).resolve()
    if st==archive or st.is_relative_to(archive) or st==(Path.home()/'nissan-dec-runs').resolve():
        raise ValueError('forced candidate refused on the archive or station store')
    if not re.fullmatch(r'part[0-9]+-[0-9]+-[0-9]+-c[0-9]+',str(config['force_candidate'])):raise ValueError('bad candidate id')

def simulate(folder,config,live=False):
    check_forced_candidate(config,live,STORE)
    db=Inventory()
    order=db.next(config['slot'])
    slot=order['source']; pid=order['part']; seed=config['seed']
    walk=config.get('walk',False)
    cam=config.get('in_hand_cam','g1_head_rgb')
    # In-hand hold frames (Amendment 4) are opt-in: only a config that names an in-hand camera (--in-hand-cam, or
    # --inhand-wrist) captures depth-only hold frames. Without it the run is main's gate-1 run, unchanged: no hold
    # frames, no in-hand estimate in the policy process (a head estimate costs about 60 s per frame).
    in_hand_hold='in_hand_cam' in config
    # Log-only visual-check estimate (TRIM_LOG_VISUAL_INHAND=1 with --inhand-dock): one wrist-camera depth frame at the first
    # visual-check hold step, estimated by the policy and written to in_hand.json. The estimate never reaches the command.
    vis_log=bool(config.get('log_visual_inhand',False))
    if vis_log:
        if not (config.get('inhand_dock') and config.get('transfer') and config.get('depth') and config.get('stock')) or in_hand_hold or walk:
            raise ValueError('log_visual_inhand needs inhand_dock with transfer, full stock and depth, and no in-hand hold or walk option')
        cam='wrist_cam'
    if cam not in CAMERAS:raise ValueError('Unknown in-hand camera')
    if walk and (slot!='S13' or not config['stock'] or not config['depth']):
        raise ValueError('Walk-to-pick requires full stock, depth and S13')
    # Transfer (opt-in): after a verified hold the policy carries the part to the destination dock (trimstack.carry).
    transfer=config.get('transfer')
    if transfer and (transfer!='D01' or walk or not config['stock'] or not config['depth'] or 'in_hand_cam' in config or config.get('inhand_wrist')):
        raise ValueError('transfer needs docked full stock depth, destination D01, and no in-hand or walk option')
    # Amendment 4 wrist configuration (flag inhand_wrist, off by default). The model is a run-local
    # scene variant with the wrist camera; TRIM_ROOT is never written. Flag off: vroot is ROOT.
    wrist=bool(config.get('inhand_wrist',False))
    if wrist and (cam!='wrist_cam' or walk or not config['stock'] or not config['depth']):
        raise ValueError('inhand_wrist needs wrist_cam, docked full stock and depth')
    # Amendment 4l selection (flag inhand_select, off by default): only on the wrist path, recorded in config.
    selection=config.get('inhand_select')
    if selection not in (None,'4l'):raise ValueError('Unknown in-hand selection')
    if selection and not wrist:raise ValueError('inhand_select needs inhand_wrist')
    # Dock wrist estimate (flag inhand_dock, opt-in, transfer only): one wrist-camera frame after the dock state,
    # with the same run-local wrist root and calibration check as the wrist path. Head depth and the carry are unchanged.
    dock_wrist=bool(config.get('inhand_dock',False))
    check_dock_flag(config,transfer,wrist)
    vroot=build_wrist_root(folder/'wrist_root') if (wrist or dock_wrist) else ROOT
    calibration=None
    if wrist or dock_wrist:
        cal=load_calibration(folder/'inhand_calibration.json')
        if cal['record']['wrist_approach_sha']!=sha(vroot/'approach.xml'):raise ValueError('Calibration is for another wrist model')
        calibration=dict(X=cal['X'],cov=cal['cov'])  # the policy receives the estimator inputs only
    weights=os.environ['TRIM_MODELS'] if (walk or transfer) else None
    xml=scene_for(slot,config['profile'],config['stock'],vroot)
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
         joint_order=[m.joint(j).name for j in range(m.njnt)],camera_model='G1 nominal head, 42 degrees vertical, 960x540, simulated',
         in_hand_cam=cam,**({'log_visual_inhand':True} if vis_log else {}),in_hand_depth_hz=100 if (in_hand_hold and not walk and config['depth']) else None,
         in_hand_approach_sha=sha(vroot/'approach.xml'),
         control_inputs_hold=['in-hand depth from '+cam+' every 100 ms during the hold (information only)'] if (in_hand_hold and not walk and config['depth']) else [],
         **({'inhand_wrist':dict(calibration_sha=sha(folder/'inhand_calibration.json'),filter='Amendment 4f WindowFilter, unchanged')} if wrist else {})))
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
    from .left_fold import fold_on,maybe_fold,check_config     # TRIM_LEFT_FOLD (default off): left arm HOME and folded thumb, held from the start
    check_config(config.get('left_rest'))
    roll_hold=maybe_hold(m,lambda:model(xml),d,folder=folder,target=config.get('left_rest'))   # left shoulder roll hold (config key)
    if fold_on():roll_hold=maybe_fold(m,lambda:model(xml),d,folder=folder)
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
    carry_eval=CarryEval(m,body,m.body('right_wrist_yaw_link').id,transfer) if transfer else None
    # Loaded characterisation (TRIM_CHAR, development): evaluation-only truth. Absent unless the env var is set.
    char_text=os.environ.get('TRIM_CHAR','')
    if char_text and not transfer:raise ValueError('TRIM_CHAR needs --transfer D01')
    if char_text:parse_char(char_text)
    char_eval=CharEval(m,ROOT,char_text,body,m.body('right_wrist_yaw_link').id,[m.body(x+'_cart').id for x in ('source','target')]) if char_text else None
    carry_log=[];carry_rng=np.random.default_rng(90003+seed);carrying=False
    if transfer:(folder/'carry').mkdir()
    public_order,public_library=public_job(order,lib)
    design=TemporaryDirectory(prefix='trim-design-')
    inputs=design_tree(vroot,design.name,all_racks=bool(transfer))
    policy_args=(b,inputs,public_order,public_library,weights,settings,config.get('turn'),config.get('force_candidate'),cam,calibration if (wrist or vis_log) else None,wrist,(os.environ.get('TRIM_INHAND_DOCK_SELECTION') or None) if vis_log else selection,transfer,dict(calibration=calibration) if dock_wrist else None)
    if os.environ.get('TRIM_RUN_B')=='1':   # run B: the policy process records its program files before the first tick and after the last one, for the evaluation (run_record.py)
        from .run_record import policy_with_program_files
        proc=ctx.Process(target=policy_with_program_files,args=(str(folder/'program_files'),)+policy_args)
    else:proc=ctx.Process(target=run_policy,args=policy_args)
    os.environ['TRIM_PLACE_BEGIN_LOG']=str(folder/'place_begin_policy.json')   # policy-side place-begin record (carry.py); default on
    proc.start();b.close();os.environ.pop('TRIM_PLACE_BEGIN_LOG',None)
    times=[];frames=[];sensors=[];ctrl=[];phases=[];events=[];info={}
    # Evaluation only (TRIM_TICK_LOG=1, default off): base pose and velocity at 50 Hz (every 20 ticks), for the per-tick command study.
    tick_truth_on=os.environ.get('TRIM_TICK_LOG','0')=='1';tick_truth=[]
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
    hold_rng=np.random.default_rng(90001+seed);hold_records=[];hold_truth=[];hold_pending={};hold_issued=[]
    run_b_rows=[];run_b_n=None      # run B (TRIM_RUN_B=1), evaluation only: true part pose in the hand at named events
    dock_rng=np.random.default_rng(90011+seed);dock_wrist_pending=False;dock_pending=None;dock_record=None
    # Evaluation only (TRIM_TRUTH_PHASES=1, default off, transfer only): in-hand truth at carry start, navigation start
    # ('Carry walk' first tick), every 2 s of walk, and dock ready.
    truth_phases=os.environ.get('TRIM_TRUTH_PHASES','0')=='1' and bool(transfer);truth_rows=[];truth_seen=set()
    # Evaluation only, default on (transfer runs): the destination-frame base truth at the policy's place-begin tick.
    place_begin_on=bool(transfer);place_begin_rows=[]
    def truth_snap(label,k):
        w=d.xmat[hand].reshape(3,3)
        return dict(label=label,k=int(k),t=round(float(d.time),4),truth_t=(w.T@(d.xpos[body]-d.xpos[hand])).tolist(),truth_R=(w.T@d.xmat[body].reshape(3,3)).tolist())
    if (in_hand_hold or vis_log) and not walk:(folder/'hold').mkdir()
    vis_done=False
    walking=walk
    observe_at=None if walk else 650
    recapture_at=None
    # Evaluator only: robot-to-fixture contact during the whole walk, before dock-ready too.
    walk_steps=0;walk_names=set();walk_first=None
    if walk:(folder/'docking').mkdir()
    continuous=longest=0;rear=np.inf;rear_history=[]
    hand=m.body('right_wrist_yaw_link').id
    # S0-16 harness truth (insert mode only): W = part pose in the wrist frame (module convention: T_part = T_wrist @ W), and the
    # pelvis pose. Sent to the policy worker as a message of its own, never inside the sensor sample. Diagnostic, labelled.
    insert_feed=None
    if os.environ.get('TRIM_INSERT_CONT')=='insert' and os.environ.get('TRIM_INSERT_STATE','truth')!='own':
        def insert_feed(d):return truth_in_hand(d,hand,body)      # body: the part of the ordered source slot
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
            for k in range(34000 if walk else (int(os.environ.get('TRIM_TRANSFER_TICKS', '90000')) if transfer else 22500)):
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
                if tick_truth_on and k%20==0:
                    tick_truth.append([d.time,d.qpos[0],d.qpos[1],d.qpos[2],d.qvel[0],d.qvel[1],d.qvel[2]])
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
                vis_now=vis_log and not vis_done and not walk and stage=='hold for visual check' and rgb is None
                if (in_hand_hold and not walk and config['depth'] and stage=='hold for visual check' and k%100==0 and rgb is None) or vis_now:
                    # Evaluator truth is read from the simulator at the capture instant, never sent to the policy.
                    depth,frame_s=capture_depth(renderer,d,cam)
                    depth=hold_noise(depth,hold_rng)
                    np.savez(folder/'hold'/f'{k:05d}.npz',depth=depth)
                    w=d.xmat[hand].reshape(3,3)
                    hold_pending[k]=dict(truth_t=(w.T@(d.xpos[body]-d.xpos[hand])).tolist(),truth_R=(w.T@d.xmat[body].reshape(3,3)).tolist(),t=round(k*.001,3))
                    if vis_now:vis_done=True
                if k==observe_at:
                    event('Register head image')
                    rgb,depth,frame_s=capture(renderer,d)
                    if not config['depth']:depth=None
                    np.savez_compressed(folder/'sensors.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                    encode_jpeg(folder/'head.jpg',rgb)
                    pose0=d.xpos[body].copy()
                if transfer and stage.startswith('Carry') and k%100==0:
                    # Transfer depth frames: the policy's own input (noise model as the hold frames), decimated 2x for the navigation.
                    depth,frame_s=capture_depth(renderer,d,'g1_head_rgb')
                    depth=hold_noise(depth,carry_rng)
                    np.savez_compressed(folder/'carry'/f'{k:05d}.npz',depth=depth[::2,::2].copy())
                if frame_s is not None:
                    ticks.append(k);captured.append(frame_s)
                tactile,tact_bias=tactile_reading(tact_buf.pop(0),tact_rng,tact_bias)
                wrist_kw={}
                if dock_wrist and dock_wrist_pending:
                    # One wrist frame, one tick after 'Destination dock ready'. Evaluator truth is read at this instant.
                    wd,wfs=capture_depth(renderer,d,'wrist_cam')
                    wd=hold_noise(wd,dock_rng)
                    w=d.xmat[hand].reshape(3,3)
                    here=dict(k=k,truth_t=(w.T@(d.xpos[body]-d.xpos[hand])).tolist(),truth_R=(w.T@d.xmat[body].reshape(3,3)).tolist(),t=round(k*.001,3))
                    if run_b_n is None:
                        dock_pending=here
                        np.savez(folder/'dock_wrist.npz',depth=wd,frame_s=wfs)   # evaluator record of the frame the policy saw
                    else:      # run B: a further picture has its own files, nothing is overwritten
                        np.savez(folder/f'run_b_wrist_{run_b_n}.npz',depth=wd,frame_s=wfs,joints=d.qpos[7:50].copy())
                        run_b_rows.append(dict(here,event='picture %d'%run_b_n));save(folder/'run_b_truth.json',run_b_rows);run_b_n=None
                    wrist_kw=dict(wrist_depth=wd,wrist_frame_s=wfs);dock_wrist_pending=False
                sample=Sample(round(k*.001,6),d.qpos[7:50].copy(),d.qvel[6:49].copy(),
                          d.sensor('imu-pelvis-angular-velocity').data.copy(),d.sensor('imu-pelvis-linear-acceleration').data.copy(),rgb,depth,frame_s,tactile,**wrist_kw)
                validate(sample)
                sensors.append(np.concatenate([sample.joints,sample.rates,sample.gyro,sample.accel,sample.tactile]))
                if insert_feed is not None and carrying:      # the carry exists from its first 'Carry' tick (carrying is last tick's flag)
                    ft=insert_feed(d); a.send(dict(harness_truth=(ft['W'],ft['pelvis_pos'],ft['pelvis_quat'],round(k*.001,6))))   # with its time (N4)
                a.send(sample)
                cmd,phase,effort,reason,packet=reply()
                if place_begin_on and place_begin_rows==[] and (folder/'place_begin_policy.json').exists():
                    # Evaluation only: the truth base pose in the destination rack frame, read on the tick the policy wrote its record.
                    place_begin_rows.append(place_begin_truth(d,m,k,json.loads((folder/'place_begin_policy.json').read_text())))
                    save(folder/'place_begin_truth.json',place_begin_rows)
                if char_eval is not None and packet is not None:char_eval.packet(k,d,packet)
                carrying=bool(transfer) and phase.startswith('Carry')
                if truth_phases and phase=='Carry posture' and 'carry_start' not in truth_seen:
                    truth_seen.add('carry_start');truth_rows.append(truth_snap('carry_start',k));save(folder/'phase_truth.json',truth_rows)
                if truth_phases and phase=='Carry walk':
                    # Navigation start is the first 'Carry walk' tick; then one snapshot every 2 s of walk time.
                    if 'nav_start' not in truth_seen:
                        truth_seen.add('nav_start');truth_nav_k=k;truth_n=1
                        truth_rows.append(truth_snap('nav_start',k));save(folder/'phase_truth.json',truth_rows)
                    elif k-truth_nav_k>=2000*truth_n:      # 1 ms ticks: exact 2 s schedule by tick count
                        truth_rows.append(truth_snap('walk_%ds'%(2*truth_n),k));truth_n+=1
                        save(folder/'phase_truth.json',truth_rows)
                if OBS_ONLY and not reason and packet is not None and packet.get('vision') and packet['vision'].get('ok'):
                    reason='observation only'
                if packet is not None and packet.get('recapture_request') and recapture_at is None:
                    recapture_at=k+1
                    with (folder/'navigation.jsonl').open('a') as log:print(json.dumps([k,'recapture_request']),file=log)
                if truth_phases and packet is not None and isinstance(packet.get('carry'),dict):
                    lab={'Destination dock ready':'dock_ready'}.get(packet['carry'].get('event'))
                    if lab and lab not in truth_seen:
                        truth_seen.add(lab);truth_rows.append(truth_snap(lab,k));save(folder/'phase_truth.json',truth_rows)
                if dock_wrist and packet is not None and isinstance(packet.get('carry'),dict) and packet['carry'].get('event')=='Destination dock ready':
                    dock_wrist_pending=True
                if dock_wrist and packet is not None and packet.get('wrist_request'):
                    dock_wrist_pending=True     # S0-16a4: the insert run's one frame at the feet gate (carry asks once)
                    run_b_n=None if packet['wrist_request'] is True else int(packet['wrist_request'])
                if packet is not None and packet.get('run_b_events'):
                    # Evaluation only, never sent back: true part pose in the hand when the policy enters a state (this tick, before the step).
                    w=d.xmat[hand].reshape(3,3)
                    run_b_rows+=[dict(event=str(e),k=k,t=round(k*.001,3),truth_t=(w.T@(d.xpos[body]-d.xpos[hand])).tolist(),
                                      truth_R=(w.T@d.xmat[body].reshape(3,3)).tolist()) for e in packet['run_b_events']]
                    save(folder/'run_b_truth.json',run_b_rows)
                if dock_wrist and packet is not None and 'dock_in_hand' in packet and dock_pending is not None:
                    # Evaluator-only: the policy's dock estimate against the truth captured at the same frame.
                    est=packet['dock_in_hand'];dock_record=dict(k=dock_pending['k'],t=dock_pending['t'],in_hand=est,err=hold_error(est,dock_pending))
                    save(folder/'inhand_dock.json',dock_record);dock_pending=None
                if packet is not None and 'dock' in packet:
                    s.update(packet)
                    with (folder/'navigation.jsonl').open('a') as log:print(json.dumps([k,packet]),file=log)
                    if packet['dock']['ready']:
                        walking=False;observe_at=k+1
                elif packet is not None and 'in_hand' in packet and k in hold_pending:
                    est=packet['in_hand'];truth=hold_pending.pop(k)
                    err=hold_error(est,truth)
                    # Wrist configuration only: the Amendment 4f issued estimate (information only).
                    issued=packet.get('in_hand_issued','absent')
                    if issued!='absent':
                        hold_issued.append(dict(k=k,t=truth['t'],issued=issued,err=hold_error(dict(ok=issued is not None,
                            T_wrist_part=None if issued is None else issued['T']),truth)))
                    hold_records.append(dict(k=k,t=truth['t'],in_hand=est,**({} if issued=='absent' else dict(in_hand_issued=issued))))
                    hold_truth.append(dict(k=k,t=truth['t'],truth_t_m=truth['truth_t'],truth_R=truth['truth_R'],
                                           **({} if err is None else dict(err)),
                                           in_gate=bool(err is not None and err['err_mm']<=5. and err['err_deg']<=3.)))
                elif packet is not None and ('carry' in packet or 'carry_end' in packet):
                    carry_log.append(packet)
                elif packet is not None and set(packet) - {'wrist_request','dock_in_hand','run_b_events'}:
                    info=packet;s.update(info)
                    save(folder/'observation.json',info)
                if stage!=phase:event(phase)
                if not np.isfinite(cmd).all():raise FloatingPointError('Non-finite motor output')
                if roll_hold is not None:cmd=roll_hold.cmd(cmd,sample.joints,sample.rates,sample.accel)
                if not np.isfinite(cmd).all():raise FloatingPointError('Non-finite motor output after the roll hold')
                ctrl.append(cmd);d.ctrl[:]=cmd
                step(m,d)
                tact_buf.append(pad_normal_forces(m,d,pad_bodies))
                if char_eval is not None:char_eval.tick(k,d)
                if not carrying:hands.observe(d.contact.geom,k)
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
                if observe_at is not None and k>=observe_at and not carrying:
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
                if carry_eval is not None and carrying:
                    if not carry_eval.started:carry_eval.start(d,k)
                    carry_eval.tick(d,k)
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
            if hold_pending:raise RuntimeError('In-hand reply missing for hold frames '+str(sorted(hold_pending)))
    finally:
        try:a.send(None)
        except (EOFError,BrokenPipeError,ConnectionResetError):pass
        a.close();proc.join(4)
        if proc.is_alive():proc.terminate();proc.join()
        design.cleanup()
        if frames:
            np.savez(folder/'frames.npz',ticks=np.asarray(ticks,dtype=np.int64),frame_s=np.asarray(captured,dtype=float))
            np.savez_compressed(folder/'trajectory.npz',qpos=frames,time=times,phase=phases,fps=25,final_qpos=d.qpos)
            if tick_truth_on:np.savez(folder/'tick_truth.npz',rows=np.asarray(tick_truth,dtype=float))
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
    if info.get('turn') is not None:outcome['turn']=info['turn']
    if carry_eval is not None:outcome['carry']=carry_eval.report(d,reason,carry_log,carry_log[-1].get('carry_end') if carry_log else None)
    if char_eval is not None:
        outcome['char']=char_eval.report(reason)
        save(folder/'char_result.json',outcome['char'])
    if config.get('force_candidate'):outcome['forced']=config['force_candidate']
    if turned:
        outcome.update(extended_hold=True,hold_ms=held_ticks,opposed_ms=opposed_ticks,
            grip_drift_mm=round(drift,3),grip_angle_deg=round(angle,3),
            min_floor_clearance_mm=round(min_height*1000,2),min_front_clearance_mm=round(min_clearance*1000,2),
            retention_screen=bool(held_ticks>=6998 and continuous>=6998 and hands.clean and not contacts and
                min_clearance>.01 and min_height>.05 and drift<=5. and angle<=3.))
    if hold_records or hold_truth:
        save(folder/'in_hand.json',hold_records)
        save(folder/'in_hand_truth.json',hold_truth)
        if wrist:wrist_result(folder,hold_records,hold_truth,hold_issued)
        acc=[h for h in hold_truth if 'err_mm' in h]
        reasons={}
        for r in hold_records:reasons[r['in_hand']['reason']]=reasons.get(r['in_hand']['reason'],0)+1
        outcome['in_hand']=dict(source='log_visual_inhand' if vis_log else 'hold',camera=cam,gate_mm=5.,gate_deg=3.,frames=len(hold_records),accepted=sum(1 for r in hold_records if r['in_hand']['ok']),
            refused_by_reason=reasons,accepted_in_gate=sum(h['in_gate'] for h in acc),accepted_out_gate=sum(not h['in_gate'] for h in acc),
            worst_accepted_err_mm=max((h['err_mm'] for h in acc),default=None),worst_accepted_err_deg=max((h['err_deg'] for h in acc),default=None),
            median_accepted_err_mm=float(np.median([h['err_mm'] for h in acc])) if acc else None,
            median_accepted_err_deg=float(np.median([h['err_deg'] for h in acc])) if acc else None)
    if info.get('estimated_pose') is not None:
        outcome['pose_error_mm']=round(1000*float(np.linalg.norm(np.asarray(info['estimated_pose'])[:3,3]-pose0)),3)
    save(folder/'audit.json',outcome)
    s.update(seconds=outcome['sim_seconds'],reason=reason,audit=outcome,state='stopped' if 'Operator' in reason else 'review',end=utc())
    if os.environ.get('TRIM_INSERT_CONT'):
        s.update(diagnostic=(('DIAGNOSTIC, own state: W and pelvis from the policy side (TRIM_INSERT_STATE=own); not a placed part, not a policy result' if os.environ.get('TRIM_INSERT_STATE','truth')=='own' else 'DIAGNOSTIC, truth fed: W and pelvis from engine truth in insert mode; not a placed part, not a policy result') if os.environ.get('TRIM_INSERT_CONT')=='insert' else 'DIAGNOSTIC: insert continuation (TRIM_INSERT_CONT). Not a policy result; the controller reads no truth.'))
        save(folder/'state.json',s)
    save(folder/'state.json',s)
    shown = dict(outcome)
    if 'char' in shown:   # per-tick creep and contact series stay in char_result.json only
        shown['char'] = {k: v for k, v in shown['char'].items() if k not in ('creep', 'contacts')}
    print(folder.name,json.dumps(shown),flush=True)

def check_dock_flag(config,transfer,wrist):
    """inhand_dock (opt-in) is allowed only on a transfer run with full stock and depth, and no hold-frame or wrist option."""
    if not config.get('inhand_dock',False):return
    if not transfer or wrist or 'in_hand_cam' in config or config.get('inhand_wrist') or not config.get('stock') or not config.get('depth'):
        raise ValueError('inhand_dock needs transfer with full stock and depth, and no in-hand hold or wrist option')

def run(folder,config,live=False):
    check_forced_candidate(config,live,STORE)
    folder.mkdir(parents=True,exist_ok=True)
    # Always record the effective policy settings, so a replay never depends on the replayer's env.
    config=dict(config,**({'relook':True,'relook_max':2} if RELOOK and 'relook' not in config else {}))
    from .run_record import environment as _env_record
    if 'left_rest' not in config:config=dict(config,left_rest=_left_rest_env())   # development default ON at 0.40 (env override)
    config=dict(config,environment=_env_record(),revision=revision(),**settings_for(config),
                source={f.name:sha(f) for f in Path(__file__).parent.glob('*.py')})
    if os.environ.get('TRIM_INSERT_CONT'):   # DEVELOPMENT (S0-15): continuation run, always labelled
        config=dict(config,diagnostic=(('DIAGNOSTIC, own state: W and pelvis from the policy side (TRIM_INSERT_STATE=own); not a placed part, not a policy result' if os.environ.get('TRIM_INSERT_STATE','truth')=='own' else 'DIAGNOSTIC, truth fed: W and pelvis from engine truth in insert mode; not a placed part, not a policy result') if os.environ.get('TRIM_INSERT_CONT')=='insert' else 'DIAGNOSTIC: insert continuation (TRIM_INSERT_CONT). Not a policy result; the controller reads no truth.'))
    if NOSLIP_EXP or SOLVER_ITER_EXP:   # solver experiment: record it so the run cannot pass as a baseline (absent by default)
        config=dict(config,solver_exp=dict(noslip_iterations=NOSLIP_EXP,iterations=SOLVER_ITER_EXP))
    if os.environ.get('TRIM_CHAR'):config=dict(config,char=os.environ['TRIM_CHAR'],char_range_m=float(os.environ.get('TRIM_CHAR_RANGE','1.8')))   # recorded only in characterisation runs
    save(folder/'config.json',config)
    try:simulate(folder,config,live)
    except Exception as exc:
        path=folder/'state.json';s=read(path) if path.exists() else {'id':folder.name}
        s.update(state='error',reason=str(exc),end=utc());save(path,s)
        raise
    finally:
        # Module record at the END of the run (main process): every loaded trimstack module, its file and sha256.
        # The policy worker is a separate process and is not covered here.
        import sys as _sys, hashlib as _hl
        _mods={}
        for _name,_mod in list(_sys.modules.items()):
            _f=getattr(_mod,'__file__',None)
            if _name.startswith('trimstack') and _f:
                _mods[_name]=dict(file=Path(_f).name,sha256=_hl.sha256(Path(_f).read_bytes()).hexdigest())
        save(folder/'modules.json',dict(main_process=True,modules=dict(sorted(_mods.items()))))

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
    p.add_argument('--turn',choices=sorted(TURN_PROFILES),default=None)
    p.add_argument('--id',required=True)
    p.add_argument('--force-candidate',default=None)
    p.add_argument('--in-hand-cam',choices=sorted(CAMERAS),default=None,help='capture in-hand hold frames with this camera (off by default)')
    p.add_argument('--dev-diagnostic',default=None)
    p.add_argument('--inhand-wrist',action='store_true',help='Amendment 4 wrist configuration (off by default)')
    p.add_argument('--inhand-calibration',default=None,help='per-shift calibration.json from trimstack.inhand_calibration')
    p.add_argument('--transfer',choices=['D01'],default=None,help='after a verified hold, carry the part to this destination dock (development, off by default)')
    p.add_argument('--left-rest',default=None,help='left shoulder roll hold: a value in [0.30, 0.50] (0.40 for the posture pairs) or off; unset = the run default (env, ON at 0.40)')
    p.add_argument('--inhand-dock',action='store_true',help='transfer only: one dock wrist-camera in-hand estimate (opt-in, needs --transfer and --inhand-calibration)')
    p.add_argument('--inhand-select',choices=['4l'],default=None,help='Amendment 4l refined-fit selection (wrist path only; default is the current estimator)')
    a=p.parse_args()
    if a.left_rest is not None and a.left_rest.lower()!='off':
        try:
            from .left_rest import checked_roll
            checked_roll(a.left_rest)
        except ValueError as exc:
            p.error(str(exc))
    if a.inhand_wrist and (a.inhand_calibration is None or a.in_hand_cam not in (None,'g1_head_rgb','wrist_cam')):
        p.error('--inhand-wrist needs --inhand-calibration and implies --in-hand-cam wrist_cam')
    if a.inhand_wrist:a.in_hand_cam='wrist_cam'
    if a.inhand_select and not a.inhand_wrist:p.error('--inhand-select needs --inhand-wrist')
    if not re.fullmatch('[a-zA-Z0-9_-]{1,65}',a.id):p.error('bad id')
    folder=STORE/a.id
    check_forced_candidate({'force_candidate':a.force_candidate,'dev_diagnostic':a.dev_diagnostic} if a.force_candidate else {},a.live,STORE)
    folder.mkdir(parents=True,exist_ok=False)
    if a.inhand_dock and (a.transfer is None or a.inhand_calibration is None or a.inhand_wrist):p.error('--inhand-dock needs --transfer and --inhand-calibration, and not --inhand-wrist')
    if a.inhand_wrist or a.inhand_dock:
        # The per-shift calibration is copied into the run folder before the run, so replay reads the same input.
        save(folder/'inhand_calibration.json',check_calibration(read(a.inhand_calibration)))
    run(folder,dict(slot=a.slot,backend=a.backend,seed=a.seed,depth=not a.rgb,profile=a.profile,stock=a.stock,walk=a.walk,**({'solver':a.solver} if a.solver!='release' else {}),**({'contact_log':True} if a.contact_log else {}),**({'turn':a.turn} if a.turn else {}),
        **({'force_candidate':a.force_candidate,'dev_diagnostic':a.dev_diagnostic} if a.force_candidate else {}),**({'inhand_dock':True} if a.inhand_dock else {}),
        **({'log_visual_inhand':True} if (a.inhand_dock and os.environ.get('TRIM_LOG_VISUAL_INHAND')=='1') else {}),
        **({'left_rest':None if a.left_rest.lower()=='off' else float(a.left_rest)} if a.left_rest is not None else {}),
        **({'transfer':a.transfer} if a.transfer else {}),**({'in_hand_cam':a.in_hand_cam} if a.in_hand_cam is not None else {}),**({'inhand_wrist':True} if a.inhand_wrist else {}),**({'inhand_select':a.inhand_select} if a.inhand_select else {})),a.live)
