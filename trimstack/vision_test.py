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
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--posture',choices=['optical','motion'],default='motion')
    parser.add_argument('--replay',action='store_true')
    args=parser.parse_args()
    if not args.replay:capture(args.root,args.out,args.posture)
    evaluate(args.out)

