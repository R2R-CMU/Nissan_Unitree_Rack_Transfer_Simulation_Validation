"""CAD to wrist contacts. Only rank() runs online; no MuJoCo dependency there."""
from pathlib import Path
from collections import Counter
import json
import hashlib
import numpy as np

def rank(library,T_world_part,limit=5,*,feasible=None,validated_only=False,**kwargs):
    """T_a_b maps b coordinates into a. Feasible callback is evaluated in the estimated world."""
    T=np.asarray(T_world_part,dtype=float)
    if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]) or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-4) or np.linalg.det(T[:3,:3])<=0:
        raise ValueError('Invalid estimated part frame')
    result=[]
    for c in library['candidates']:
        if validated_only and not c.get('validated',False): continue
        A=T@np.asarray(c['T_part_hand'])
        p={**c,'T_world_hand':A.tolist()}
        if feasible is None or feasible(p):result.append(p)
    return sorted(result,key=lambda c:-(int(c['validated'])*100+c['quality']))[:limit]

def _synergies(rng,n):
    yaw=rng.uniform(-.43,.43,n);pitch=rng.uniform(-.43,.43,n)
    spread=rng.uniform(-.5,.5,n)
    opened=np.zeros((n,7))
    opened[:,0]=spread
    opened[:,1]=rng.uniform(-.99,-.37,n)
    opened[:,2]=rng.uniform(-1.50,-.85,n)-opened[:,1]-.6
    opened[:,[3,5]]=rng.uniform(0,.20,(n,2))
    opened[:,[4,6]]=rng.uniform(0,.24,(n,2))
    closed=opened.copy()
    closed[:,1]=np.maximum(-1.045,closed[:,1]-rng.uniform(.16,.42,n))
    closed[:,2]=np.maximum(-1.742,closed[:,2]-rng.uniform(.18,.40,n))
    closed[:,[3,5]]+=rng.uniform(.22,.52,(n,2))
    closed[:,[4,6]]+=rng.uniform(.05,.32,(n,2))
    return opened,closed,pitch,yaw

def _screen(b,pose0,openq,closeq,details=False):
    d=b.d
    def query(p,q):
        b.update(p,q)
        return b.hits()
    a,z=query(pose0,openq)
    if ((a==0)&(z!=5)).any():return 'fixture'
    if (a>0).any():return 'open-contact'
    p=pose0.copy()
    for offset in (.022,.044,.068):
        p[0]=pose0[0]-offset
        a,z=query(p,openq)
        if ((a!=0)|(z!=5)).any():return 'blocked-approach'
    touched={}
    for t in (.15,.30,.45,.60,.78,1.):
        a,z=query(pose0,openq+t*(closeq-openq))
        if ((a==0)&(z!=5)).any():return 'closing-on-rack'
        if (a==1).any():return 'palm-contact'
        for j in np.unique(a[a>=2]):
            if j in touched:continue
            ids=np.flatnonzero(a==j)
            sel=ids[np.argmin(d.contact.dist[ids])]
            pos=d.contact.pos[sel].copy()
            normal=d.contact.frame[sel,:3].copy()
            if b.groups[d.contact.geom[sel,0]]==5:normal=-normal
            touched[int(j)]=[float(t),pos,normal]
        if len(touched)==3:break
    if not (2 in touched and len(touched)>=2):return 'one-sided'
    fingers=[j for j in touched if j!=2]
    thumb=touched[2]
    opp=np.array([-(thumb[2]@touched[j][2]) for j in fingers])
    if opp.max()<.32:return 'oblique'
    span=np.array([touched[j][1][0]-thumb[1][0] for j in fingers])
    quality=1.5*opp.mean()+.5*len(fingers)+.7*np.clip(span.mean()/.05,-1,1)-np.std([t[0] for t in touched.values()])
    return quality,touched

def _sample(b,seed,count):
    from .grasp_bench import Rot,NAMES,T,pose
    rng=np.random.default_rng(seed)
    inv=np.linalg.inv(b.T)
    n=count
    tri=b.triangles@b.T[:3,:3].T+b.T[:3,3]
    norm=b.normals@b.T[:3,:3].T
    xyz=tri.mean(axis=1)
    area=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
    allow=(xyz[:,0]<.063)&(xyz[:,0]>.004)&(abs(norm[:,0])<.7)&(xyz[:,2]>-.075)
    if not allow.any():raise ValueError('No accessible frontal surface')
    weights=area*allow*np.exp(-xyz[:,0]/.018)
    j=rng.choice(len(xyz),n,p=weights/weights.sum())
    p=xyz[j];normal=norm[j]*rng.choice([-1.,1.],n)[:,None]
    roll=np.arctan2(normal[:,2],normal[:,1])+rng.normal(0,.44,n)
    opened,closed,pitch,yaw=_synergies(rng,n)
    R=Rot.from_euler('xyz',np.stack([roll,pitch,yaw],axis=1))
    mat=R.as_matrix()
    q=opened
    l=-.0458*np.sin(q[:,1])-.036*np.sin(q[:,1]+q[:,2])
    u=.0163+.0458*np.cos(q[:,1])+.036*np.cos(q[:,1]+q[:,2])
    pad=np.array([.0645+l*np.cos(q[:,0]),u,-l*np.sin(q[:,0])]).T
    anchored=p+mat[:,:,1]*rng.uniform(.0134,.021,n)[:,None]
    xyz=anchored-R.apply(pad)
    poses=np.c_[xyz,np.roll(R.as_quat(),1,axis=1)]
    candidates=[]
    reasons=Counter()
    for i in range(n):
        checked=_screen(b,poses[i],opened[i],closed[i])
        if isinstance(checked,str):
            reasons[checked]+=1;continue
        q,ts=checked
        touched=[dict(digit=['thumb','index','middle'][j-2],closure_fraction=a,
            point_part_m=(inv[:3,:3]@p+inv[:3,3]).tolist(),normal_part=(inv[:3,:3]@u).tolist()) for j,(a,p,u) in ts.items()]
        H=inv@T(mat[i],xyz[i])
        candidates.append(dict(id=f'{b.pid}-{seed}-{i}',T_part_hand=H.tolist(),
            open=dict(zip(NAMES,opened[i].tolist())),close=dict(zip(NAMES,closed[i].tolist())),
            approach_m=.08,quality=float(q),validated=False,contacts=touched))
    return candidates,reasons
def generate(root,part_id,seed=37,count=768,**kwargs):
    """Offline only. Samples object-frame approaches against a design fixture."""
    from .grasp_bench import Bench,hand_hash,digest
    b=Bench(root,part_id,spec=kwargs.get('spec'))
    b.settle()
    candidates,reasons=_sample(b,seed,count)
    return dict(version=1,part_id=part_id,hand_sha256=hand_hash(root),mesh_sha256=digest(b.directory/'visual.stl'),seed=seed,count=count,
        reasons=dict(reasons),candidates=sorted(candidates,key=lambda a:-a['quality'])[:64])

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('part_id')
    parser.add_argument('output',type=Path)
    parser.add_argument('--count',type=int,default=768)
    parser.add_argument('--seed',type=int,default=37)
    args=parser.parse_args()
    lib=generate(args.root,args.part_id,args.seed,args.count)
    print(args.part_id,len(lib['candidates']),lib['reasons'])
    args.output.write_text(json.dumps(lib,indent=2,allow_nan=False)+'\n')
