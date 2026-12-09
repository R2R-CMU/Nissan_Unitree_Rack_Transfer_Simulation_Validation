"""v2 (adds: multi-start along the part axes for partial views; free-space score: projected model surface that
facing the camera must not lie in front of the observed depth, which removes sliding along a flat face).
Licence-clean baseline for mark-free part pose: fit the part's shape-only mesh to the masked depth points (robust
point-to-mesh ICP with trimming), initialised from the nominal seated orientation (world yaw 0, as the pigeonhole
holds it; real parts vary +-12 deg) and the mask centroid. Scored against the true pose in the camera frame (camera
rigid on the robot, so this is the robot-relative error). Optional depth noise: sigma = 1 mm + 2 mm * z^2 (z in m),
plus 5 % dropout. Usage: icp_baseline.py <noise 0|1> [data dirs...] -> icp_<noise>.json"""
import sys, json, glob, numpy as np, trimesh
from scipy.spatial import cKDTree
import os
noise=int(sys.argv[1]); dirs=sys.argv[2:] or sorted(glob.glob('data/s*'))
MODE=os.environ.get('MODE','o')   # o = source pigeonhole (build.py); hand / placed (build_views.py)
MESH={}
def mesh(part):
    if part not in MESH:
        m=trimesh.load(f'meshes/{part}.obj',force='mesh'); pts,fi=trimesh.sample.sample_surface_even(m,8000,seed=0)
        MESH[part]=(m,pts,m.face_normals[fi])
    return MESH[part]
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def kabsch(A,B):
    ca,cb=A.mean(0),B.mean(0); U,S,Vt=np.linalg.svd((A-ca).T@(B-cb)); D=np.diag([1,1,np.sign(np.linalg.det(Vt.T@U.T))])
    R=Vt.T@D@U.T; return R, cb-R@ca
rng=np.random.default_rng(0); rows=[]
for dd in dirs:
    for f in sorted(glob.glob(dd+f'/{MODE}[0-9]*.npz')):
        z=np.load(f,allow_pickle=True); M=z['mask']
        if M.sum()<200: continue
        dep=z['depth'].astype(float); K=z['K']
        if noise:
            dep=dep+rng.normal(0,1,dep.shape)*(.001+.002*dep**2); M=M&(rng.random(M.shape)>.05)
        v,u=np.nonzero(M); zz=dep[v,u]
        P=np.stack([(u-K[0,2])*zz/K[0,0],(v-K[1,2])*zz/K[1,1],zz],1)
        if len(P)>2000: P=P[rng.choice(len(P),2000,replace=False)]
        part=str(z['part']); m,S,N=mesh(part)
        def fit(Rc,t):
            for it in range(40):
                cam_in_part=-Rc.T@t                       # camera centre in the part frame
                vis=np.einsum('ij,ij->i',N,S-cam_in_part)<0  # model samples facing the camera (self-occlusion ignored)
                tree=cKDTree(S[vis]); Q=(P-t)@Rc; d,idx=tree.query(Q); keep=d<np.percentile(d,85)
                Rn,tn=kabsch(S[vis][idx[keep]],P[keep]); dt=np.linalg.norm(tn-t); Rc,t=Rn,tn
                if dt<1e-5 and it>5: break
            return Rc,t,float(np.median(d))
        R0=z['T_cam'][:3,:3].T            # nominal part orientation (world identity) seen from the camera
        if MODE!='o':
            # In hand / placed there is no fixed nominal attitude; the pipeline has a prior (grasp entry / placement plan).
            # Emulated as the TRUE camera-frame rotation perturbed by 8 deg about a random axis (an assumption).
            ax=rng.normal(size=3); ax/=np.linalg.norm(ax); a=np.radians(8); Kx=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
            R0=z['T_part_cam'][:3,:3]@(np.eye(3)+np.sin(a)*Kx+(1-np.cos(a))*Kx@Kx)
        H_,W_=dep.shape
        def freespace(Rc,t):
            X=S@Rc.T+t; cam_in_part=-Rc.T@t; vis=np.einsum('ij,ij->i',N,S-cam_in_part)<0; X=X[vis]
            X=X[X[:,2]>.05]; uu=np.round(K[0,0]*X[:,0]/X[:,2]+K[0,2]).astype(int); vv=np.round(K[1,1]*X[:,1]/X[:,2]+K[1,2]).astype(int)
            ok=(uu>=0)&(uu<W_)&(vv>=0)&(vv<H_)
            if not ok.any(): return 1.
            dz=dep[vv[ok],uu[ok]]-X[ok,2]          # >0: the camera sees FARTHER than the model surface -> model is in free space
            return float(np.mean(dz>.008))
        best=None; ext=m.extents
        yaws=[-12,-6,0,6,12] if MODE=='o' else [0]
        for yaw in np.radians(yaws):
            Rz=np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]]); Ri=R0@Rz
            starts=[np.zeros(3)]+[s_*f*ext[a]*np.eye(3)[a] for a in range(3) for f in (.25,.5) for s_ in (-1,1)]
            for off in starts:
                ti=P.mean(0)-Ri@(m.centroid+off)
                r=fit(Ri,ti)
                if ang(R0.T@r[0])>25: continue          # prior attitude (pigeonhole seat / plan): reject far poses
                score=r[2]+.01*freespace(r[0],r[1])      # 10 mm penalty per unit fraction of model in free space
                if best is None or score<best[3]: best=(*r,score)
        if best is None: rows.append(dict(file=f,part=part,cam='head' if 'head' in f else 'wrist',slot=int(z['slot']),err_mm=None,err_deg=None,npts=int(len(P)))); continue
        Rc,t,dres,_=best; d=np.array([dres])
        T=z['T_part_cam']; et=float(np.linalg.norm(t-T[:3,3])*1000); er=ang(Rc.T@T[:3,:3])
        rows.append(dict(file=f,part=part,cam='head' if 'head' in f else 'wrist',slot=int(z['slot']),err_mm=round(et,2),err_deg=round(er,2),
                         init_mm=None,resid_mm=round(float(np.median(d))*1000,2),npts=int(len(P))))
json.dump(rows,open(f'icp2_{MODE}_{noise}.json','w'),indent=1)
FAM={0:'pillar',1:'backdoor',2:'hatch'}
fam=lambda p:{'01':'?'}.get(p[-2:], None)
def s(x): x=np.array([v for v in x if v is not None]) if any(v is not None for v in x) else np.array([np.nan]); return '%5.1f / %5.1f / %6.1f'%(np.median(x),np.percentile(x,90),x.max())
for cam in ('head','wrist','all'):
    R=[r for r in rows if cam=='all' or r['cam']==cam]
    print(MODE,'noise',noise,'%-5s n %3d no fit %d | mm %s | deg %s'%(cam,len(R),sum(r['err_mm'] is None for r in R),s([r['err_mm'] for r in R]),s([r['err_deg'] for r in R])))
