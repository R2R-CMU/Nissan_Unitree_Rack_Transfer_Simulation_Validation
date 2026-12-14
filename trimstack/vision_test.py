"""Head-camera pose evaluation only. Generates isolated sensor packets and a separate truth file."""
from pathlib import Path
import argparse,json,time,sys
import numpy as np
from scipy.spatial.transform import Rotation
if __package__:
    from .vision import estimate,make_spec,_design
    from .motion import observe_qpos
else:
    from vision import estimate,make_spec,_design
    from motion import observe_qpos
import mujoco as mj

def transform(R,t):
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=t
    return T

def dock(s,reach,alt):
    q=np.array(s["qpos_at_target"])
    arm=reach["arm_order"]
    if alt:
        if s["row"]==1:
            q[3:7]=Rotation.from_euler("y",-9,degrees=True).as_quat(scalar_first=True)
            q[21]=-.5
        elif s["row"]==2:q[21]=-.46
        elif s['row'] in (5,6):q[0]-=.16
    return q

def capture(root,out,posture="motion"):
    assert not out.exists()
    out.mkdir(parents=True)
    (out/'packets').mkdir()
    slots,parts=_design(str(root))
    reach=json.loads((root/'reach.json').read_text())
    fixtures=json.loads((root/'reports/fixtures_5090.json').read_text())['runs']
    m=mj.MjModel.from_xml_path(str(root/'g1_free.xml'))
    d=mj.MjData(m)
    rng=np.random.default_rng(572)
    truth={}
    with mj.Renderer(m,width=960,height=540,max_geom=8000) as renderer:
        for trial in ['nominal','observe','observe13','observe17','observe31','observe_empty','observe_empty_noise']:
            seed={'observe13':13,'observe17':17,'observe31':31,'observe_empty_noise':31}.get(trial)
            alt=trial.startswith('observe')
            slots0=next(r['slots'] for r in fixtures if r['case']=='source' and r['seed']==seed)
            for i,s in enumerate(reach['slots'][:30]):
                name=trial+'_'+s['id']
                q=observe_qpos(root,s["id"]) if alt and posture=="motion" else dock(s,reach,alt)
                for j,angle in zip(reach['arm_order'],s['arm_rad'][0]):q[m.joint(j).qposadr[0]]=angle
                d.qpos[:50]=q
                if seed:
                    d.qpos[:2]+=rng.uniform(-.002,.002,2)
                    d.qpos[3:7]=(Rotation.from_euler('z',rng.uniform(-.18,.18),degrees=True)*Rotation.from_quat(q[3:7],scalar_first=True)).as_quat(scalar_first=True)
                d.qpos[50:]=np.ravel([r['final_qpos'] for r in slots0])
                absent='empty' in trial
                if absent:d.qpos[50+7*i]=3.
                mj.mj_forward(m,d)
                renderer.disable_depth_rendering();renderer.update_scene(d,camera='g1_head_rgb');rgb=renderer.render()
                renderer.enable_depth_rendering();renderer.update_scene(d,camera='g1_head_rgb');depth=renderer.render()
                if seed:
                    depth+=rng.normal(0,.0006,depth.shape)
                    depth[rng.random(depth.shape)<.05]=0.
                    rgb=np.clip(rgb.astype(float)*rng.uniform(.78,1.15)+rng.normal(0,2,rgb.shape),0,255).astype(np.uint8)
                spec=make_spec(root,s['id'],q)
                cam=d.cam('g1_head_rgb')
                Tc=np.linalg.inv(transform(cam.xmat.reshape(3,3)@np.diag([1,-1,-1]),cam.xpos))
                part=d.body('part_'+s['id'])
                gt=Tc@transform(part.xmat.reshape(3,3),part.xpos)
                truth[name]={'absent':absent,'part':slots[s['id']]['part'],'T':gt.tolist() if not absent else None}
                np.savez(out/'packets'/(name+'.npz'),rgb=rgb,depth=depth,spec=json.dumps(spec))
            print('rendered',trial,flush=True)
    (out/'truth.json').write_text(json.dumps(truth))

def score(T,gt):
    return dict(mm=float(1000*np.linalg.norm(T[:3,3]-gt[:3,3])),
                deg=float(np.degrees(Rotation.from_matrix(T[:3,:3].T@gt[:3,:3]).magnitude())),
                offset_160mm_error=float(1000*np.linalg.norm((T[:3,:]-gt[:3,:])@np.array([-.16,0,0,1]))))

def evaluate(out):
    estim=[]
    for packet in sorted((out/'packets').glob('*.npz')):
        a=np.load(packet,allow_pickle=False)
        spec=json.loads(str(a['spec']))
        for tag,depth in [('rgb',None),('rgbd',a['depth'])]:
            r=estimate(a['rgb'],depth,spec)
            estim.append(dict(name=packet.stem,profile=tag,**r))
    truth=json.loads((out/'truth.json').read_text())
    for r in estim:
        gt=truth[r['name']]
        r.update(part=gt['part'],absent=gt['absent'])
        if not r['absent'] and r['ok']:
            r.update(score(np.array(r['T_camera_part']),np.array(gt['T'])))
    (out/'poses.json').write_text(json.dumps(estim,indent=1,allow_nan=False))
    for tag in ['nominal','observe','observe13','observe17','observe31','observe_empty','observe_empty_noise']:
        for family in ['part1','part2','part3']:
            parts=[r for r in estim if r['name'].rsplit('_',1)[0]==tag and r['profile']=='rgbd' and r['part']==family]
            taken=[r for r in parts if r['ok']]
            errs=[r['mm'] for r in taken if 'mm' in r]
            print(tag,family,len(taken),'/',len(parts), 'mm median/max', np.round(np.percentile(errs,[50,100]),2) if errs else '-',
                  'joint <10mm/5deg',sum(r.get('mm',1000)<10 and r.get('deg',1000)<5 for r in taken),flush=True)
def crouch_qpos(root,sid,dz):
    """Lower the pelvis by dz with both feet kept planted (leg IK from approach_align)."""
    from .motion import _Arm
    from .approach_align import _plan
    from .motion import Unreachable
    q=observe_qpos(root,sid)
    goal=q.copy();goal[2]-=dz
    return _plan(_Arm(root),q,goal)[-1].copy()

def capture_stress(root,out,slots_sel,rng_seed,draws,crouch=0.,shift_y=0.):
    """Fresh head-camera stress set: observe posture, new RNG, stocked states from the
    existing source fixtures (seeds None/13/17/31). Every fourth draw of a slot is empty."""
    assert not out.exists()
    out.mkdir(parents=True)
    (out/'packets').mkdir()
    slots,parts=_design(str(root))
    reach=json.loads((root/'reach.json').read_text())
    fixtures=json.loads((root/'reports/fixtures_5090.json').read_text())['runs']
    states=[next(r['slots'] for r in fixtures if r['case']=='source' and r['seed']==sd) for sd in (None,13,17,31)]
    m=mj.MjModel.from_xml_path(str(root/'g1_free.xml'))
    d=mj.MjData(m)
    rng=np.random.default_rng(rng_seed)
    truth={}
    with mj.Renderer(m,width=960,height=540,max_geom=8000) as renderer:
        for k in range(draws):
            slots0=states[k%len(states)]
            for sid in slots_sel:
                i=next(j for j,x in enumerate(reach['slots'][:30]) if x['id']==sid)
                s=reach['slots'][i]
                name=f'stress{k:02d}_{sid}'
                q=observe_qpos(root,sid) if not crouch else crouch_qpos(root,sid,crouch)
                q[1]+=shift_y  # upper-bound probe: whole-robot lateral offset, not a walk
                for j,angle in zip(reach['arm_order'],s['arm_rad'][0]):q[m.joint(j).qposadr[0]]=angle
                d.qpos[:50]=q
                d.qpos[:2]+=rng.uniform(-.002,.002,2)
                d.qpos[3:7]=(Rotation.from_euler('z',rng.uniform(-.18,.18),degrees=True)*Rotation.from_quat(q[3:7],scalar_first=True)).as_quat(scalar_first=True)
                d.qpos[50:]=np.ravel([r['final_qpos'] for r in slots0])
                absent=(k%4==3)
                if absent:d.qpos[50+7*i]=3.
                for offset in range(50,m.nq,7):
                    yaw=rng.uniform(-.00872,.00872)
                    d.qpos[offset:offset+2]+=rng.uniform(-.002,.002,2)
                    d.qpos[offset+3:offset+7]=(Rotation.from_euler('z',np.degrees(yaw),degrees=True)*Rotation.from_quat(d.qpos[offset+3:offset+7],scalar_first=True)).as_quat(scalar_first=True)
                mj.mj_forward(m,d)
                renderer.disable_depth_rendering();renderer.update_scene(d,camera='g1_head_rgb');rgb=renderer.render()
                renderer.enable_depth_rendering();renderer.update_scene(d,camera='g1_head_rgb');depth=renderer.render()
                depth+=rng.normal(0,.0006,depth.shape)
                depth[rng.random(depth.shape)<.05]=0.
                rgb=np.clip(rgb.astype(float)*rng.uniform(.78,1.15)+rng.normal(0,2,rgb.shape),0,255).astype(np.uint8)
                spec=make_spec(root,sid,q)
                cam=d.cam('g1_head_rgb')
                Tc=np.linalg.inv(transform(cam.xmat.reshape(3,3)@np.diag([1,-1,-1]),cam.xpos))
                part=d.body('part_'+sid)
                gt=Tc@transform(part.xmat.reshape(3,3),part.xpos)
                truth[name]={'absent':absent,'part':slots[sid]['part'],'T':gt.tolist() if not absent else None}
                np.savez(out/'packets'/(name+'.npz'),rgb=rgb,depth=depth,spec=json.dumps(spec))
            print('rendered draw',k,flush=True)
    (out/'truth.json').write_text(json.dumps(truth))

def evaluate_stress(out):
    truth=json.loads((out/'truth.json').read_text())
    rows=[]
    for name,gt in sorted(truth.items()):
        a=np.load(out/'packets'/(name+'.npz'),allow_pickle=False)
        r=estimate(a['rgb'],a['depth'],json.loads(str(a['spec'])))
        e=score(np.array(r['T_camera_part']),np.array(gt['T'])) if r['ok'] and not gt['absent'] else {}
        rows.append(dict(name=name,slot=name.split('_')[1],absent=gt['absent'],ok=r['ok'],reason=r['reason'],
                         band=r.get('wall_band_m'),**e))
    (out/'stress.json').write_text(json.dumps(rows,indent=1,allow_nan=False))
    present=[r for r in rows if not r['absent']]
    acc=[r for r in present if r['ok']]
    print('present',len(present),'accepted',len(acc),'within 10mm/5deg',sum(r['mm']<10 and r['deg']<5 for r in acc),flush=True)
    print('absent',sum(r['absent'] for r in rows),'false positives',sum(r['ok'] for r in rows if r['absent']),flush=True)
    print('accepted error mm p50/p95/max',np.round(np.percentile([r['mm'] for r in acc],[50,95,100]),2) if acc else '-',
          'deg max',round(max((r['deg'] for r in acc),default=0),2),flush=True)
    print('via wall band',sum(1 for r in acc if r['band']),flush=True)
    for r in present:
        if not r['ok']:print('MISS',r['name'],r['reason'],flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--posture',choices=['optical','motion'],default='motion')
    parser.add_argument('--replay',action='store_true')
    parser.add_argument('--stress',action='store_true',help='fresh stress set instead of the default trials')
    parser.add_argument('--slots',default='S25,S26,S27,S28,S29,S30')
    parser.add_argument('--rng',type=int,default=9001)
    parser.add_argument('--draws',type=int,default=20)
    parser.add_argument('--shift-y',type=float,default=0.,dest='shift_y')
    parser.add_argument('--crouch',type=float,default=0.,help='pelvis drop in metres for a second, crouched view')
    args=parser.parse_args()
    if args.stress:
        if not args.replay:capture_stress(args.root,args.out,args.slots.split(','),args.rng,args.draws,args.crouch,args.shift_y)
        evaluate_stress(args.out)
    else:
        if not args.replay:capture(args.root,args.out,args.posture)
        evaluate(args.out)

