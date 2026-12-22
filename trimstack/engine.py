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
OBS_ONLY=os.environ.get('TRIM_OBS_ONLY','0')=='1'   # dev scans only: stop after the first registered observation

def scene_for(slot,profile,stock,root=ROOT):
    if stock and profile!='standard':raise ValueError('Use standard contacts for a full rack')
    if stock:return (Path(root)/'g1_free.xml').read_text()
    sys.path.insert(0,str(ROOT/'tools'))
    from build import make,with_fine_contacts
    sc=read(ROOT/'scene.json')
    if profile=='fine':sc=with_fine_contacts(sc)
    return make(sc,[next(p for p in sc['placements'] if p['slot']==slot)],'free')

def model(xml):
    # Only the asset search path changes. MJCF names and coordinates are unchanged.
    return mj.MjModel.from_xml_string(xml.replace('meshdir="."',f'meshdir="{ROOT}"'))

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

def noise_key(seed,k,config):
    """Seed of the declared observation noise at tick k. Unchanged when no noise_draw is set (dev, NOTES 55.17e)."""
    nd=config.get('noise_draw')
    return [90003,seed,k] if nd is None else [90003,seed,k,int(nd)]

def stereo_depth_noise(depth,seed,baseline=.07,disp_px=.08,floor=.0006,edge_drop=.5):
    """Declared sensor noise for observation frames (dev flag observation_noise, default off; NOTES 55.15b).
    Per-pixel sigma_z = sqrt(floor^2 + (z^2 * disp_px / (f * baseline))^2), f from the head camera (42 deg vertical
    field, image height of the frame); half of the pixels on depth edges (neighbour jump above 2 cm) and 5 % of all
    pixels are dropped to zero. Seeded, so the stored frame is the frame the policy received."""
    rng=np.random.default_rng(seed)
    h=depth.shape[0]; f=h*.5/np.tan(np.deg2rad(.5*42))
    z=np.where(np.isfinite(depth)&(depth>0),depth,0.)
    sig=np.sqrt(floor**2+(z**2*disp_px/(f*baseline))**2)
    d=z+rng.normal(0,1,z.shape)*sig
    gx=np.zeros_like(z);gy=np.zeros_like(z)
    gx[:,1:]=np.abs(z[:,1:]-z[:,:-1]);gy[1:,:]=np.abs(z[1:,:]-z[:-1,:])
    edge=np.maximum(gx,gy)>.02
    d[edge&(rng.random(z.shape)<edge_drop)]=0.
    d[rng.random(z.shape)<.05]=0.
    d[~(z>0)]=0.       # no return stays no return (noise must not make a negative depth)
    return np.maximum(d,0.).astype(np.float32)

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

def shelf_summary(folder,truth,info):
    """Evaluator-only stage table for the shelf_regrasp dev flag: truth snapshots at each phase change and image
    capture, and the policy's pulled-part and base estimates against truth at the same instant."""
    log=info.get('shelf',[]) if isinstance(info,dict) else []
    save(folder/'shelf_stages.json',dict(truth=truth,policy=log))
    caps={round(r['frame_s'],6):r for r in truth if r['tag']=='capture'}
    first=lambda pred:next((r for r in truth if pred(r)),None)
    out=dict(events=[e.get('event') for e in log],stop=next((e['reason'] for e in log if e.get('event')=='stop'),None))
    est=[]
    for e in log:
        if e.get('event')!='pulled estimate':continue
        row=dict(ok=e.get('ok'),reason=e.get('reason'),median_mm=e.get('median_mm'),points=e.get('points'))
        r=caps.get(round(e.get('frame_s',-1.),6))
        if e.get('ok') and r is not None:
            T=np.asarray(e['T_world_part']);R=np.asarray(r['part_R'])
            row.update(err_mm=round(float(np.linalg.norm(T[:3,3]-np.asarray(r['part_xyz']))*1000),2),
                       err_deg=round(float(np.degrees(np.linalg.norm(Rotation.from_matrix(T[:3,:3].T@R).as_rotvec()))),3))
        if r is not None:row.update(truth_tilt_deg=r['part_tilt_deg'],truth_rear_m=r['part_rear_m'],truth_on_rack=r['part_on_rack'])
        est.append(row)
    out['estimates']=est
    # Release: part state when the stow starts (hand open and retracted) and when the arm has stowed.
    for n in (1,2):
        a=first(lambda r,n=n:r['tag']=='phase' and r.get('phase')==f'release {n} | stow arm')
        b=first(lambda r,n=n:r['tag']=='phase' and r.get('phase')!=f'release {n} | stow arm' and a is not None and r['k']>a['k'])
        if a is not None:
            out[f'release_{n}']=dict(tilt_deg_at_stow=a['part_tilt_deg'],z_m_at_stow=a['part_xyz'][2],rear_m=a['part_rear_m'],
                                     on_rack=a['part_on_rack'],robot_on_part=a['robot_on_part'],
                                     **({} if b is None else dict(tilt_deg_after=b['part_tilt_deg'],z_m_after=b['part_xyz'][2],
                                                                    on_rack_after=b['part_on_rack'],robot_on_part_after=b['robot_on_part'])))
    a=first(lambda r:r['tag']=='phase' and str(r.get('phase','')).startswith('step back'))
    b=first(lambda r:r['tag']=='phase' and r.get('phase')=='stance transition')
    if a is not None and b is not None:
        sb=next((e for e in log if e.get('event')=='stance estimate'),None)
        out['step_back']=dict(realised_back_m=round(a['base_xyz'][0]-b['base_xyz'][0],4),
                              lateral_m=round(b['base_xyz'][1]-a['base_xyz'][1],4),yaw_change_deg=round(b['base_yaw_deg']-a['base_yaw_deg'],3),
                              **({} if sb is None else dict(base_est_err_x_m=round(sb['base_xy'][0]-b['base_xyz'][0],4),
                                                            base_est_err_y_m=round(sb['base_xy'][1]-b['base_xyz'][1],4))))
        out['step_back']['policy_moves']=[{k:v for k,v in e.items() if k not in ('state','event')}
                                          for e in log if e.get('event')=='step back end']
        out['step_back']['moves']=len(out['step_back']['policy_moves'])
        cap=first(lambda r:r['tag']=='capture' and r['k']>b['k'])
        if sb is not None and 'centred_xy' in sb and cap is not None:
            # The policy's stance (pelvis re-centred over the feet) against truth at the first pulled-part image.
            out['step_back'].update(stance_est_err_x_m=round(sb['centred_xy'][0]-cap['base_xyz'][0],4),
                                    stance_est_err_y_m=round(sb['centred_xy'][1]-cap['base_xyz'][1],4),
                                    stance_truth_x_m=cap['base_xyz'][0],stance_truth_yaw_deg=cap['base_yaw_deg'])
    return out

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

def check_regrasp_bank(bank,slot):
    """Start check for a regrasp bank (NOTES 55.17d). A part2 bank must carry provenance from the registered rule
    (grasp_bank.py) for this slot, and must hold as many candidates as the rule admitted. Otherwise it is refused
    with a message; no bank is substituted. Banks of other parts are not checked here."""
    if bank.get('part_id',"part2")!='part2':return      # the rule's banks carry part_id; a bank without it is treated as part2
    pr=bank.get('provenance')
    if not isinstance(pr,dict):raise ValueError('regrasp bank refused: no provenance (not built by the registered rule); slot %s'%slot)
    if pr.get('slot')!=slot:raise ValueError('regrasp bank refused: built for slot %s, run slot is %s'%(pr.get('slot'),slot))
    n=len(bank.get('candidates',[]))
    if n!=pr.get('admitted'):
        raise ValueError('regrasp bank refused: %d candidates, the rule admitted %s'%(n,pr.get('admitted')))

def mount_error(m,seed,deg,mm,cam='g1_head_rgb'):
    """Dev flag mount_error (NOTES 55.17d), default off. A constant mounting error of the SIMULATED head camera only:
    a rotation of deg about an axis and an offset of mm, both drawn from the run seed. Applied to the model of the
    engine, so the rendered images carry it; the policy process keeps its nominal camera model and does not know it.
    The rotation is about the camera axes (Rcam @ Rerr) and the offset is in camera coordinates."""
    from scipy.spatial.transform import Rotation as Rot
    cid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,cam)
    if cid<0:raise ValueError('mount_error: no camera %s in the model'%cam)
    rng=np.random.default_rng([91011,int(seed)])
    ax=rng.normal(size=3);ax/=np.linalg.norm(ax)
    t=rng.normal(size=3);t=t/np.linalg.norm(t)*(float(mm)/1000.)
    w,x,y,z=m.cam_quat[cid]
    Rc=Rot.from_quat([x,y,z,w]).as_matrix()
    xyzw=Rot.from_matrix(Rc@Rot.from_rotvec(ax*np.radians(float(deg))).as_matrix()).as_quat()
    m.cam_quat[cid]=[xyzw[3],xyzw[0],xyzw[1],xyzw[2]]
    m.cam_pos[cid]=m.cam_pos[cid]+Rc@t
    return dict(camera=cam,deg=float(deg),mm=float(mm),axis=[round(float(v),6) for v in ax],
                offset_cam_mm=[round(float(v)*1000,4) for v in t])

def simulate(folder,config,live=False):
    check_forced_candidate(config,live,STORE)
    db=Inventory()
    order=db.next(config['slot'])
    slot=order['source']; pid=order['part']; seed=config['seed']
    walk=config.get('walk',False)
    # Dev flag observation_noise (NOTES 55.15b), default off: declared sensor noise on the observation frames only
    # (head image at observe 2 and recapture images). Absent or None keeps the committed, noise-free path.
    obs_noise=config.get('observation_noise')
    if obs_noise not in (None,'stereo'):raise ValueError('observation_noise must be stereo or absent')
    cam=config.get('in_hand_cam','g1_head_rgb')
    # In-hand hold frames (Amendment 4) are opt-in: only a config that names an in-hand camera (--in-hand-cam, or
    # --inhand-wrist) captures depth-only hold frames. Without it the run is main's gate-1 run, unchanged: no hold
    # frames, no in-hand estimate in the policy process (a head estimate costs about 60 s per frame).
    in_hand_hold='in_hand_cam' in config
    if cam not in CAMERAS:raise ValueError('Unknown in-hand camera')
    if walk and (slot!='S13' or not config['stock'] or not config['depth']):
        raise ValueError('Walk-to-pick requires full stock, depth and S13')
    # Amendment 4 wrist configuration (flag inhand_wrist, off by default). The model is a run-local
    # scene variant with the wrist camera; TRIM_ROOT is never written. Flag off: vroot is ROOT.
    wrist=bool(config.get('inhand_wrist',False))
    if wrist and (cam!='wrist_cam' or walk or not config['stock'] or not config['depth']):
        raise ValueError('inhand_wrist needs wrist_cam, docked full stock and depth')
    # Amendment 4l selection (flag inhand_select, off by default): only on the wrist path, recorded in config.
    selection=config.get('inhand_select')
    if selection not in (None,'4l'):raise ValueError('Unknown in-hand selection')
    if selection and not wrist:raise ValueError('inhand_select needs inhand_wrist')
    vroot=build_wrist_root(folder/'wrist_root') if wrist else ROOT
    calibration=None
    if wrist:
        cal=load_calibration(folder/'inhand_calibration.json')
        if cal['record']['wrist_approach_sha']!=sha(vroot/'approach.xml'):raise ValueError('Calibration is for another wrist model')
        calibration=dict(X=cal['X'],cov=cal['cov'])  # the policy receives the estimator inputs only
    weights=os.environ['TRIM_MODELS'] if walk else None
    # Dev flag shelf_regrasp (default off): docked shelf-supported stroke, release, SONIC step back and regrasp.
    # The policy receives the SONIC weights path and the public near-CoM bank copied into the run folder.
    shelf=bool(config.get('shelf_regrasp',False))
    if shelf and (walk or wrist or in_hand_hold or not config['depth'] or config.get('insert_pull') is not None
                  or config.get('turn') or config.get('force_candidate')):
        raise ValueError('shelf_regrasp is docked, depth on, without in-hand frames, insert_pull, turn or forcing')
    if shelf and (db.slots[slot]['mode']!='insert' or db.slots[slot]['row']<2):
        # The sequence constants (STROKES, STEP_BACK_M, FINAL_PULL_M) come from the S07 planner search. Row-1 base
        # handling after the step back is fixed (Pick keep_base), but the S01 sequence (0.16 m first stroke, a third
        # stroke with no base move, 0.30 m withdraw) is not implemented, so row 1 stays refused.
        raise ValueError('shelf_regrasp needs an insert-mode slot above row 1')
    shelf_job=None
    if shelf:
        bank=read(folder/'regrasp_bank.json')
        if bank.get('part_id',pid)!=pid:raise ValueError('Regrasp bank is for another part')
        keys=('id T_part_hand open close approach_m quality validated '
              'closure_allowance_rad sampled_rack_lower_mm sort_score bench_full cluster').split()
        shelf_job=dict(weights=os.environ['TRIM_MODELS'],bank=[{k:c[k] for k in keys if k in c} for c in bank['candidates']])
        if config.get('stroke1_set'):
            # Dev flag (default off): the stroke-1 set copied into the run folder, public grasp keys only.
            s1=read(folder/'stroke1_set.json')
            if s1.get('part_id')!=pid or s1.get('slot')!=slot or not s1['candidates']:
                raise ValueError('Stroke-1 set is empty or for another part or slot')
            shelf_job['stroke1']=[{k:c[k] for k in keys if k in c} for c in s1['candidates']]
        if config.get('regrasp_recentre'):
            # Dev flag (default off, NOTES 38): re-centre before the body-clearing regrasp variants.
            if config['regrasp_recentre'] not in ('refused','always'):raise ValueError('unknown regrasp_recentre')
            shelf_job['regrasp_recentre']=config['regrasp_recentre']
        if config.get('regrasp_recentre_again'):
            # Dev flag (default off, NOTES 48): one further re-centre to the first move's full goal after a refused plan.
            if config['regrasp_recentre_again'] is not True:raise ValueError('regrasp_recentre_again must be true')
            if not config.get('regrasp_recentre'):raise ValueError('regrasp_recentre_again needs regrasp_recentre')
            shelf_job['regrasp_recentre_again']=True
        if config.get('lateral_walls'):
            # Dev flag (default off, NOTES 54): rack-wall lateral correction, guarded registration, re-look on refusal.
            if config['lateral_walls'] is not True:raise ValueError('lateral_walls must be true')
            shelf_job['lateral_walls']=True
        if config.get('lateral_visible_face'):
            # Dev flag (default off, NOTES 55): wall fit predicts the visible face; needs lateral_walls.
            if config['lateral_visible_face'] is not True:raise ValueError('lateral_visible_face must be true')
            if not config.get('lateral_walls'):raise ValueError('lateral_visible_face needs lateral_walls')
            shelf_job['lateral_visible_face']=True
        if config.get('regrasp_squeeze') is not None:
            # Dev flag (default off, NOTES 42): regrasp finger squeeze (rad) beyond the close target.
            if not 0.<float(config['regrasp_squeeze'])<=.14:raise ValueError('regrasp_squeeze out of range')
            shelf_job['regrasp_squeeze']=float(config['regrasp_squeeze'])
        if config.get('plan_dump') is not None:
            # Dev flag (default off, NOTES 55.19): one JSON line per planner call and tick, written only (absolute path).
            if not isinstance(config['plan_dump'],str) or not os.path.isabs(config['plan_dump']):raise ValueError('plan_dump must be an absolute path')
            shelf_job['plan_dump']=config['plan_dump']
        if config.get('release2_relax'):
            # Dev flag (default off, NOTES 40): refusal-based release-2 retract alternatives.
            if config['release2_relax'] is not True:raise ValueError('release2_relax must be true')
            shelf_job['release2_relax']=True
    elif config.get('stroke1_set'):
        raise ValueError('stroke1_set needs shelf_regrasp')
    elif config.get('release2_relax'):
        raise ValueError('release2_relax needs shelf_regrasp')
    elif config.get('regrasp_squeeze') is not None:
        raise ValueError('regrasp_squeeze needs shelf_regrasp')
    elif config.get('plan_dump') is not None:
        raise ValueError('plan_dump needs shelf_regrasp')
    elif config.get('regrasp_recentre'):
        raise ValueError('regrasp_recentre needs shelf_regrasp')
    elif config.get('regrasp_recentre_again'):
        raise ValueError('regrasp_recentre_again needs shelf_regrasp')
    elif config.get('lateral_walls'):
        raise ValueError('lateral_walls needs shelf_regrasp')
    elif config.get('lateral_visible_face'):
        raise ValueError('lateral_visible_face needs shelf_regrasp')
    xml=scene_for(slot,config['profile'],config['stock'],vroot)
    m=model(xml);d=mj.MjData(m)
    if config.get('mount_error') is not None:
        if len(config['mount_error'])!=2 or not all(np.isfinite(float(v)) and float(v)>=0 for v in config['mount_error']):
            raise ValueError('mount_error needs [deg, mm], finite and >= 0')
        save(folder/'mount_error.json',mount_error(m,config['seed'],*config['mount_error']))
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
         in_hand_cam=cam,in_hand_depth_hz=100 if (in_hand_hold and not walk and config['depth']) else None,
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
    inputs=design_tree(vroot,design.name)
    proc=ctx.Process(target=run_policy,args=(b,inputs,public_order,public_library,weights,settings,config.get('turn'),config.get('force_candidate'),cam,calibration,wrist,selection,shelf_job))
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
    hold_rng=np.random.default_rng(90001+seed);hold_records=[];hold_truth=[];hold_pending={};hold_issued=[]
    if in_hand_hold and not walk:(folder/'hold').mkdir()
    walking=walk
    observe_at=None if walk else 650
    # Dev flag observe_frames (NOTES 55.17), default 1 = off: the vote frames are the ticks of first_vote.vote_ticks
    # after the first look (the first look is the first of them).
    vote_extra=set()
    if int(config.get('observe_frames',1))>1 and observe_at is not None:
        from .first_vote import vote_ticks
        vote_extra=set(vote_ticks(observe_at,config['observe_frames']))-{observe_at}
    shelf_depth=False;shelf_truth=[]  # shelf_regrasp only: head depth every 100 ms on request; evaluator snapshots
    def shelf_snapshot(k,tag,**kw):
        # Evaluator only. Never sent to the policy.
        R=d.xmat[body].reshape(3,3)
        yaw=float(np.degrees(np.arctan2(2*(d.qpos[3]*d.qpos[6]+d.qpos[4]*d.qpos[5]),1-2*(d.qpos[5]**2+d.qpos[6]**2))))
        g=d.contact.geom
        shelf_truth.append(dict(k=k,t=round(float(d.time),4),tag=tag,base_xyz=d.qpos[:3].round(5).tolist(),base_yaw_deg=round(yaw,3),
            part_xyz=d.xpos[body].round(5).tolist(),part_R=R.round(6).tolist(),part_tilt_deg=round(float(np.degrees(np.arccos(np.clip(R[2,2],-1,1)))),3),
            part_rear_m=round(float((bounds@R[0]).max()+d.xpos[body,0]),4),
            part_on_rack=bool((obj[g[:,0]]&fixture[g[:,1]]|obj[g[:,1]]&fixture[g[:,0]]).any()),
            robot_on_part=bool((obj[g[:,0]]&robot[g[:,1]]|obj[g[:,1]]&robot[g[:,0]]).any()),**kw))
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
            for k in range(34000 if walk else 70000 if shelf else 22500):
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
                if (walking or shelf_depth) and k%100==0:
                    mj.mj_forward(m,d)
                    rgb,depth,frame_s=capture(renderer,d)
                    if seed:
                        depth+=rng.normal(0,.0006,depth.shape)
                        depth[rng.random(depth.shape)<.05]=0.
                    if walking:np.savez(folder/'docking'/f'{k:05d}.npz',depth=depth)
                    rgb=None
                if k==recapture_at:
                    event('Register second head image')
                    rgb,depth,frame_s=capture(renderer,d)
                    if not config['depth']:depth=None
                    if obs_noise and depth is not None:depth=stereo_depth_noise(depth,noise_key(seed,k,config))
                    np.savez_compressed(folder/f'recapture-{k:05d}.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                    if shelf:
                        shelf_snapshot(k,'capture',frame_s=frame_s)
                        recapture_at=None
                    if settings['relook']:
                        # Evaluator-only record of the simulator state at the capture tick. Never sent to the policy.
                        np.savez(folder/f'evaluator-qpos-{k:05d}.npz',qpos=d.qpos.copy())
                        recapture_at=None
                if settings['relook'] and k==observe_at:
                    np.savez(folder/f'evaluator-qpos-{k:05d}.npz',qpos=d.qpos.copy())
                if in_hand_hold and not walk and config['depth'] and stage=='hold for visual check' and k%100==0 and rgb is None:
                    # Evaluator truth is read from the simulator at the capture instant, never sent to the policy.
                    depth,frame_s=capture_depth(renderer,d,cam)
                    depth=hold_noise(depth,hold_rng)
                    np.savez(folder/'hold'/f'{k:05d}.npz',depth=depth)
                    w=d.xmat[hand].reshape(3,3)
                    hold_pending[k]=dict(truth_t=(w.T@(d.xpos[body]-d.xpos[hand])).tolist(),truth_R=(w.T@d.xmat[body].reshape(3,3)).tolist(),t=round(k*.001,3))
                if k==observe_at or k in vote_extra:
                    # Vote frames (dev flag observe_frames, NOTES 55.17): the same capture as the first look, at 100 ms steps.
                    event('Register head image' if k==observe_at else 'Register vote frame')
                    rgb,depth,frame_s=capture(renderer,d)
                    if not config['depth']:depth=None
                    if obs_noise and depth is not None:depth=stereo_depth_noise(depth,noise_key(seed,k,config))
                    if k==observe_at:
                        np.savez_compressed(folder/'sensors.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                        encode_jpeg(folder/'head.jpg',rgb)
                        pose0=d.xpos[body].copy()
                    else:
                        np.savez_compressed(folder/f'vote-{k:05d}.npz',rgb=rgb,**({'depth':depth} if depth is not None else {}))
                if frame_s is not None:
                    ticks.append(k);captured.append(frame_s)
                tactile,tact_bias=tactile_reading(tact_buf.pop(0),tact_rng,tact_bias)
                sample=Sample(round(k*.001,6),d.qpos[7:50].copy(),d.qvel[6:49].copy(),
                          d.sensor('imu-pelvis-angular-velocity').data.copy(),d.sensor('imu-pelvis-linear-acceleration').data.copy(),rgb,depth,frame_s,tactile)
                validate(sample)
                sensors.append(np.concatenate([sample.joints,sample.rates,sample.gyro,sample.accel,sample.tactile]))
                a.send(sample)
                cmd,phase,effort,reason,packet=reply()
                if vote_extra and isinstance(packet,dict) and packet.get('vision') is not None:
                    vote_extra=set()     # the vote is decided: no further vote frames are captured (NOTES 55.17)
                if OBS_ONLY and not reason and packet is not None and packet.get('vision') and packet['vision'].get('ok'):
                    reason='observation only'
                if packet is not None and packet.get('recapture_request') and recapture_at is None:
                    recapture_at=k+1
                    with (folder/'navigation.jsonl').open('a') as log:print(json.dumps([k,'recapture_request']),file=log)
                if shelf and packet is not None and 'want_depth' in packet:
                    shelf_depth=bool(packet['want_depth'])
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
                elif packet is not None:
                    info=packet;s.update(info)
                    save(folder/'observation.json',info)
                if stage!=phase:
                    if shelf:shelf_snapshot(k,'phase',phase=phase)
                    event(phase)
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
                    if contact_log and stage in ('align','entry','preshape','guarded approach','close','check grip'):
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
    from .motion import ARM_VEL_REF
    if ARM_VEL_REF:outcome['arm_vel_ref']=True  # dev Pick-law velocity reference (NOTES 41), never a gate run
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
        outcome['in_hand']=dict(camera=cam,gate_mm=5.,gate_deg=3.,frames=len(hold_records),accepted=sum(1 for r in hold_records if r['in_hand']['ok']),
            refused_by_reason=reasons,accepted_in_gate=sum(h['in_gate'] for h in acc),accepted_out_gate=sum(not h['in_gate'] for h in acc),
            worst_accepted_err_mm=max((h['err_mm'] for h in acc),default=None),worst_accepted_err_deg=max((h['err_deg'] for h in acc),default=None),
            median_accepted_err_mm=float(np.median([h['err_mm'] for h in acc])) if acc else None,
            median_accepted_err_deg=float(np.median([h['err_deg'] for h in acc])) if acc else None)
    if info.get('estimated_pose') is not None:
        outcome['pose_error_mm']=round(1000*float(np.linalg.norm(np.asarray(info['estimated_pose'])[:3,3]-pose0)),3)
    if shelf:outcome['shelf_regrasp']=shelf_summary(folder,shelf_truth,info)
    save(folder/'audit.json',outcome)
    s.update(seconds=outcome['sim_seconds'],reason=reason,audit=outcome,state='stopped' if 'Operator' in reason else 'review',end=utc())
    save(folder/'state.json',s)
    print(folder.name,json.dumps(outcome),flush=True)

def run(folder,config,live=False):
    check_forced_candidate(config,live,STORE)
    folder.mkdir(parents=True,exist_ok=True)
    # Always record the effective policy settings, so a replay never depends on the replayer's env.
    config=dict(config,**({'relook':True,'relook_max':2} if RELOOK and 'relook' not in config else {}))
    config=dict(config,revision=revision(),**settings_for(config),
                source={f.name:sha(f) for f in Path(__file__).parent.glob('*.py')},
                **({'regrasp_bank_sha':sha(folder/'regrasp_bank.json')} if config.get('shelf_regrasp') else {}),
                **({'stroke1_set_sha':sha(folder/'stroke1_set.json')} if config.get('stroke1_set') and config.get('shelf_regrasp') else {}))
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
    p.add_argument('--turn',choices=sorted(TURN_PROFILES),default=None)
    p.add_argument('--id',required=True)
    p.add_argument('--force-candidate',default=None)
    p.add_argument('--in-hand-cam',choices=sorted(CAMERAS),default=None,help='capture in-hand hold frames with this camera (off by default)')
    p.add_argument('--dev-diagnostic',default=None)
    p.add_argument('--inhand-wrist',action='store_true',help='Amendment 4 wrist configuration (off by default)')
    p.add_argument('--inhand-calibration',default=None,help='per-shift calibration.json from trimstack.inhand_calibration')
    p.add_argument('--inhand-select',choices=['4l'],default=None,help='Amendment 4l refined-fit selection (wrist path only; default is the current estimator)')
    p.add_argument('--shelf-regrasp',default=None,help='dev only: shelf-supported stroke, release, step back and regrasp; value is the near-CoM bank json (off by default)')
    p.add_argument('--stroke1-set',default=None,help='dev only, with --shelf-regrasp: stroke-1 candidate set json (grasp_slot admit; off by default)')
    p.add_argument('--regrasp-recentre',choices=['refused','always'],default=None,help='dev only, with --shelf-regrasp: re-centre before the body-clearing regrasp variants (NOTES 38; off by default)')
    p.add_argument('--lateral-walls',action='store_true',help='dev only, with --shelf-regrasp: rack-wall lateral correction of the base and guarded pulled-part registration, re-look on refusal (NOTES 54; off by default)')
    p.add_argument('--observe-frames',type=int,default=1,help='dev only: multi-frame vote for the first head estimate, N frames per group at 100 ms steps, 1 = off (NOTES 55.17)')
    p.add_argument('--mount-error',nargs=2,type=float,default=None,metavar=('DEG','MM'),help='dev only: constant mounting error of the simulated head camera (rotation DEG, offset MM), drawn from the run seed, not known to the policy; off by default (NOTES 55.17d)')
    p.add_argument('--noise-draw',type=int,default=None,help='dev only: a further seed for the observation noise draws (default unchanged: the noise follows the scene seed; NOTES 55.17e)')
    p.add_argument('--plan-dump',default=None,help='dev only: absolute path of a JSON-lines planner dump (shelf regrasp); off by default (NOTES 55.19)')
    p.add_argument('--observation-noise',action='store_true',help='dev only: declared stereo sensor noise on the observation frames (head image, recaptures), seeded; off by default (NOTES 55.15b)')
    p.add_argument('--lateral-visible-face',action='store_true',help='dev only, with --lateral-walls: the wall fit predicts the visible face (wall + side * (t/2 + residual)) instead of the wall centre (NOTES 55; off by default)')
    p.add_argument('--regrasp-recentre-again',action='store_true',help='dev only, with --shelf-regrasp and --regrasp-recentre: one further re-centre to the first move goal after a refused plan (NOTES 48; off by default)')
    p.add_argument('--release2-relax',action='store_true',help='dev only, with --shelf-regrasp: refusal-based release-2 retract alternatives (NOTES 40; off by default)')
    p.add_argument('--regrasp-squeeze',type=float,default=None,help='dev only, with --shelf-regrasp: regrasp finger squeeze rad (0-0.14; NOTES 42; off by default)')
    p.add_argument('--insert-pull',type=float,default=None,help='dev only: shelf-supported pull (m, 0.05-0.30) on insert-mode slots (off by default)')
    a=p.parse_args()
    if a.inhand_wrist and (a.inhand_calibration is None or a.in_hand_cam not in (None,'g1_head_rgb','wrist_cam')):
        p.error('--inhand-wrist needs --inhand-calibration and implies --in-hand-cam wrist_cam')
    if a.inhand_wrist:a.in_hand_cam='wrist_cam'
    if a.inhand_select and not a.inhand_wrist:p.error('--inhand-select needs --inhand-wrist')
    if not re.fullmatch('[a-zA-Z0-9_-]{1,65}',a.id):p.error('bad id')
    if a.stroke1_set and not a.shelf_regrasp:p.error('--stroke1-set needs --shelf-regrasp')
    if a.regrasp_recentre and not a.shelf_regrasp:p.error('--regrasp-recentre needs --shelf-regrasp')
    if a.release2_relax and not a.shelf_regrasp:p.error('--release2-relax needs --shelf-regrasp')
    if a.plan_dump is not None and (not a.shelf_regrasp or not os.path.isabs(a.plan_dump)):p.error('--plan-dump needs --shelf-regrasp and an absolute path')
    if a.lateral_walls and not a.shelf_regrasp:p.error('--lateral-walls needs --shelf-regrasp')
    if a.lateral_visible_face and not a.lateral_walls:p.error('--lateral-visible-face needs --lateral-walls')
    if a.observe_frames>1 and (a.walk or a.rgb):p.error('--observe-frames is for the docked depth observation (not --walk, not --rgb)')
    if a.noise_draw is not None and (a.noise_draw<1 or not a.observation_noise):p.error('--noise-draw needs --observation-noise and a draw N >= 1 (draw 0 would repeat the default noise)')
    if a.observe_frames<1:p.error('--observe-frames must be at least 1')
    if a.regrasp_recentre_again and (not a.shelf_regrasp or not a.regrasp_recentre):p.error('--regrasp-recentre-again needs --shelf-regrasp and --regrasp-recentre')
    if a.regrasp_squeeze is not None and (not a.shelf_regrasp or not 0.<a.regrasp_squeeze<=.14):p.error('--regrasp-squeeze needs --shelf-regrasp and 0 < rad <= 0.14')
    stroke1=read(Path(a.stroke1_set)) if a.stroke1_set else None
    if stroke1 is not None and (stroke1.get('slot')!=a.slot or not stroke1.get('candidates')):
        p.error('--stroke1-set is empty or for another slot')
    folder=STORE/a.id
    check_forced_candidate({'force_candidate':a.force_candidate,'dev_diagnostic':a.dev_diagnostic} if a.force_candidate else {},a.live,STORE)
    folder.mkdir(parents=True,exist_ok=False)
    if a.inhand_wrist:
        # The per-shift calibration is copied into the run folder before the run, so replay reads the same input.
        save(folder/'inhand_calibration.json',check_calibration(read(a.inhand_calibration)))
    if a.shelf_regrasp:
        # The bank is copied into the run folder before the run (its hash goes into config.json). Sensor replay
        # does not support this flag.
        bank=read(a.shelf_regrasp)
        check_regrasp_bank(bank,a.slot)        # refuses a bank that the rule did not build for this slot (NOTES 55.17d)
        save(folder/'regrasp_bank.json',bank)
    if a.stroke1_set:
        save(folder/'stroke1_set.json',stroke1)
    run(folder,dict(slot=a.slot,backend=a.backend,seed=a.seed,depth=not a.rgb,profile=a.profile,stock=a.stock,walk=a.walk,**({'solver':a.solver} if a.solver!='release' else {}),**({'contact_log':True} if a.contact_log else {}),**({'turn':a.turn} if a.turn else {}),
        **({'force_candidate':a.force_candidate,'dev_diagnostic':a.dev_diagnostic} if a.force_candidate else {}),
        **({'in_hand_cam':a.in_hand_cam} if a.in_hand_cam is not None else {}),**({'inhand_wrist':True} if a.inhand_wrist else {}),**({'inhand_select':a.inhand_select} if a.inhand_select else {}),
        **({'insert_pull':a.insert_pull} if a.insert_pull is not None else {}),**({'shelf_regrasp':True} if a.shelf_regrasp else {}),**({'stroke1_set':True} if a.stroke1_set else {}),**({'regrasp_recentre':a.regrasp_recentre} if a.regrasp_recentre else {}),**({'regrasp_recentre_again':True} if a.regrasp_recentre_again else {}),**({'lateral_walls':True} if a.lateral_walls else {}),**({'lateral_visible_face':True} if a.lateral_visible_face else {}),**({'observation_noise':'stereo'} if a.observation_noise else {}),**({'noise_draw':a.noise_draw} if a.noise_draw is not None else {}),**({'mount_error':[a.mount_error[0],a.mount_error[1]]} if a.mount_error else {}),**({'observe_frames':a.observe_frames} if a.observe_frames>1 else {}),**({'release2_relax':True} if a.release2_relax else {}),**({'regrasp_squeeze':a.regrasp_squeeze} if a.regrasp_squeeze is not None else {}),**({'plan_dump':a.plan_dump} if a.plan_dump is not None else {})),a.live)
