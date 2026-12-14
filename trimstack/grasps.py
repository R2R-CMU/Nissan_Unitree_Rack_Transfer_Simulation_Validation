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
    return sorted(result,key=lambda c:-(int(c['validated'])*100+c.get('sort_score',c['quality'])))[:limit]

def _synergies(rng,n,mode):
    tight=mode=="aligned"
    a=.26 if tight else .43
    yaw=rng.uniform(-a,a,n);pitch=rng.uniform(-a,a,n)
    spread=rng.uniform(-.5,.5,n)
    opened=np.zeros((n,7))
    opened[:,0]=spread
    opened[:,1]=rng.uniform(-.92,-.35,n) if tight else rng.uniform(-.99,-.37,n)
    opened[:,2]=rng.uniform(-1.50,-.85,n)-opened[:,1]-.6
    opened[:,[3,5]]=rng.uniform(0,.20,(n,2))
    opened[:,[4,6]]=rng.uniform(0,.24,(n,2))
    closed=opened.copy()
    closed[:,1]=np.maximum(-1.045,closed[:,1]-rng.uniform(.16,.42,n))
    closed[:,2]=np.maximum(-1.742,closed[:,2]-rng.uniform(.18,.40,n))
    closed[:,[3,5]]+=rng.uniform(.22,.52,(n,2))
    closed[:,[4,6]]+=rng.uniform(.05,.32,(n,2))
    if mode=="tucked":
        tuck=rng.integers(0,2,n)
        for j in (0,1):
            idx=tuck==j
            fingers=slice(3+2*j,5+2*j)
            opened[idx,fingers]=rng.uniform([1.15,1.42],[1.55,1.70],(idx.sum(),2))
            closed[idx,fingers]=opened[idx,fingers]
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

def _sample(b,seed,count,mode="wide"):
    tight=mode=="aligned"
    from .grasp_bench import Rot,NAMES,T,pose
    rng=np.random.default_rng(seed)
    inv=np.linalg.inv(b.T)
    n=count
    tri=b.triangles@b.T[:3,:3].T+b.T[:3,3]
    norm=b.normals@b.T[:3,:3].T
    xyz=tri.mean(axis=1)
    area=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
    allow=(xyz[:,0]<(.045 if tight else .063))&(xyz[:,0]>(.006 if tight else .004))&(abs(norm[:,0])<.7)&(xyz[:,2]>-.075)
    if not allow.any():raise ValueError('No accessible frontal surface')
    weights=area*allow*np.exp(-xyz[:,0]/.018)
    j=rng.choice(len(xyz),n,p=weights/weights.sum())
    p=xyz[j];normal=norm[j]*rng.choice([-1.,1.],n)[:,None]
    roll=np.arctan2(normal[:,2],normal[:,1])+rng.normal(0,.27 if tight else .44,n)
    opened,closed,pitch,yaw=_synergies(rng,n,mode)
    R=Rot.from_euler('xyz',np.stack([roll,pitch,yaw],axis=1))
    mat=R.as_matrix()
    q=opened
    l=-.0458*np.sin(q[:,1])-.036*np.sin(q[:,1]+q[:,2])
    u=.0163+.0458*np.cos(q[:,1])+.036*np.cos(q[:,1]+q[:,2])
    pad=np.array([.0645+l*np.cos(q[:,0]),u,-l*np.sin(q[:,0])]).T
    anchored=p+mat[:,:,1]*(rng.uniform(.014,.027,n) if tight else rng.uniform(.0134,.021,n))[:,None]
    xyz=anchored-R.apply(pad)
    poses=np.c_[xyz,np.roll(R.as_quat(),1,axis=1)]
    candidates=[]
    reasons=Counter()
    limits=b.limits
    in_range=((np.minimum(opened,closed)>=limits[:,0]) & (np.maximum(opened,closed)<=limits[:,1])).all(axis=1)
    for i in range(n):
        if not in_range[i]:
            reasons['joint-limit']+=1;continue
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

def _sample_ensemble(b,program):
    samples=[];rejected=Counter()
    for seed,n,mode in program:
        c,r=_sample(b,seed,n,mode)
        samples+=c
        rejected.update(r)
    return samples,rejected

# Fixed before the held-out suite. Each seed gets its own wrist/finger distribution.
SEARCH=((37,12000,'aligned'),(83,100000,'wide'),(123,140000,'tucked'))

def soften(candidate,increment):
    """Bound commanded overtravel beyond the initial contact sample for each digit."""
    from .grasp_bench import NAMES
    start=np.ones(7)
    for h in candidate['contacts']:
        i=2*['thumb','index','middle'].index(h['digit'])+1
        start[i:i+2]=h['closure_fraction']
    q,r=[np.array([candidate[k][j]for j in NAMES]) for k in ('open','close')]
    end=q+np.sign(r-q)*np.minimum(np.abs(r-q),np.maximum(0,start-.12)*np.abs(r-q)+increment)
    return {**candidate,'id':candidate['id']+'-c'+str(round(increment*1000)),
            'close':dict(zip(NAMES,end.tolist())),'closure_allowance_rad':increment}

def _refine(candidates):
    """Softer closures are separate motor commands, not extra CAD samples."""
    for c in candidates:
        # Test several commands for each opposed grip to avoid commanding through the object.
        for allowance in (.042,.080,.120):
            yield soften(c,allowance)
        yield c

def _contact_review(b,c,approved=(),keepout=()):
    """Nearest exact triangle by bounding sphere, verified by point-to-triangle distances."""
    from scipy.spatial import cKDTree
    from trimesh.triangles import closest_point
    if not hasattr(b,'tree'):
        centers=b.triangles.mean(axis=1)
        b.tree=cKDTree(centers)
        b.radius=np.max(np.linalg.norm(b.triangles-centers[:,None,:],axis=2))
    def contained(p,boxes):
        return any(np.all((np.array(lo)<=p)&(p<=np.array(hi))) for lo,hi in boxes)
    gaps=[]
    for h in c['contacts']:
        p=np.array(h['point_part_m'])
        d,i=b.tree.query(p)
        idx=b.tree.query_ball_point(p,d+b.radius+1e-9)
        near=closest_point(b.triangles[idx],np.broadcast_to(p,(len(idx),3)))
        dist=np.linalg.norm(near-p,axis=1)
        q=near[dist.argmin()]
        h['skin_point_m']=q.tolist()
        h['skin_error_mm']=round(float(dist.min())*1000,4)
        if contained(q,keepout) or (approved and not contained(q,approved)):return 'outside-contact-mask'
        gaps.append(float(dist.min()))
    if max(gaps)>.003:return 'skin-gap'
    return ''

def _clearance(b,c):
    from .grasp_bench import NAMES,pose
    h=pose(b.T@np.asarray(c['T_part_hand']))
    q,r=[np.array([c[k][j]for j in NAMES]) for k in ('open','close')]
    vals=[]
    for t in np.linspace(-1,1,11):
        p=h.copy()
        p[0]+=min(0,t)*c['approach_m']
        b.update(p,q+max(0,t)*(r-q))
        vals.append([b.gap(b.digit_pairs),b.gap(b.rack_pairs)])
    return np.min(vals,axis=0)

def _geometry(b,candidates,spec):
    from .grasp_bench import T
    rejects=[];pool=[]
    for c in candidates:
        why=_contact_review(b,c,spec.get('approved_contact_boxes_m',()),spec.get('keep_out_boxes_m',()))
        for p in _refine([c]):
            reason=why
            dist,rack=_clearance(b,p)
            if dist<0:reason='self-crossing'
            if rack<0:reason='rack-contact'
            F=np.array(p['T_part_hand'])
            weight=spec.get('mass_bounds_kg',[0,b.meta['mass_kg']])[1]*9.81
            moment=weight*np.linalg.norm(np.array(b.meta['com_m'])-F[:3,3])
            if moment>spec.get('wrist_limit_Nm',5.):reason='wrist-moment'
            if reason:
                rejects.append(dict(id=p['id'],reason=reason))
                continue
            axis=b.T[:3,:3].T@np.asarray([1.,0.,0.])
            pre=T(p=-p['approach_m']*axis)@F
            p.update(T_part_pregrasp=pre.tolist(),approach_part=axis.tolist(),
                     extraction_part=(-axis).tolist(),clear_draw_m=b.meta['size_m'][0]+.062,
                     release=p['open'],max_payload_moment_Nm=round(float(moment),4),
                     sampled_digit_lower_mm=round(float(dist)*1000,3),
                     sampled_rack_lower_mm=round(float(rack)*1000,3))
            pool.append(p)
    return pool,rejects

def _prioritize(pool,cap=64):
    """One command per contact cluster first, then alternatives with different squeeze."""
    packet=[]
    for c in pool:
        gap=c['sampled_rack_lower_mm']
        allowance=c.get('closure_allowance_rad',.175)
        quality=c['quality']+.25*min(1.,gap/2)-2*abs(allowance-.08)-.12*max(h['skin_error_mm']for h in c['contacts'])
        packet.append({**c,'geometry_score':c['quality'],'quality':quality})
    chosen=[];others=[];seen=set()
    for c in sorted(packet,key=lambda x:-x['quality']):
        h=np.array(c['T_part_hand'])
        cluster=tuple(np.round(h[:3,3]/.02).tolist()+np.round(h[:3,1]/.3).tolist())
        c['cluster']=list(map(int,cluster))
        if cluster in seen:
            others.append(c)
            continue
        seen.add(cluster)
        chosen.append(c)
    result=(chosen+others)[:cap]
    for i,c in enumerate(result):
        c['sort_score']=cap-i
    return result

# Prespecified sensitivity cases. Offsets perturb the commanded wrist frame.
STRESS={
    'out-left':{'offset':[-.002,.002,0.],'roll':.01745329252},
    'in-right':{'offset':[.002,-.002,0.],'roll':-.01745329252},
    'higher':{'offset':[0.,0.,.002]},
    'lower':{'offset':[0.,0.,-.002]},
    'friction':{'mu_scale':.78},
    'mass':{'mass_scale':1.04,'com_m':[.003,-.001,.001]},
    'latency':{'delay_ms':25},
    'softer':{'stiff_time_scale':1.25},
    'combined':{'offset':[.001,-.001,.001],'roll':-.00873,'mu_scale':.85,'mass_scale':1.02,
                'com_m':[.002,.001,0.],'delay_ms':10,'stiff_time_scale':1.1},
}

def _bench_tests(root,pid,spec,commands,profile,stress=False):
    from .grasp_bench import Bench,run
    checks=[]
    if not commands:return checks
    b=Bench(root,pid,profile,spec)
    cases=STRESS if stress else {'nominal':{}}
    for name,case in cases.items():
        model={k:v for k,v in case.items() if k in ('mass_scale','com_m','mu_scale','stiff_time_scale')}
        b.vary(**model)
        for c in commands:
            command={k:v for k,v in case.items() if k not in model}
            res=run(b,c,extract=c['clear_draw_m'],**command)
            res.update(profile=profile,case=name)
            checks.append(res)
    return checks
