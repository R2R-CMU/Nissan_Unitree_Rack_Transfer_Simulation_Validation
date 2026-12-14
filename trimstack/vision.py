"""Marker-free source recognition. OpenCV camera axes: right, down, forward.

Inputs are head pixels, head depth if available, sensor timestamps, encoder FK
at the estimated dock and a public slot/CAD description. No scene instance,
actual part transform, simulated contacts or simulator IDs enter this module.
"""
from functools import lru_cache
from pathlib import Path
from time import perf_counter
import json
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

# Second-pass exclusion (m) for the lateral mouth walls, seen obliquely from some views.
WALL_BAND_M=.02

@lru_cache(3)
def _kinematics(root):
    import mujoco as mj
    return mj.MjModel.from_xml_path(str(Path(root)/'approach.xml'))

@lru_cache(3)
def _design(root):
    scene=json.loads((Path(root)/'scene.json').read_text())
    # Source (S01-S30) and destination (D01-D18) openings share one id space.
    return {s['id']:s for r in scene['racks'] for s in r['slots']},{p['id']:p for p in scene['parts']}

def make_spec(root,slot,qpos_robot_est,now_s=0.,frame_s=None):
    """qpos_robot_est = estimated floating root wxyz pose and 43 joint encoders.
    Pass a 50-vector from onboard estimates. Never pass the simulator base pose.
    """
    import mujoco as mj
    root=str(Path(root).resolve())
    q=np.asarray(qpos_robot_est,float)
    if q.shape!=(50,) or not np.all(np.isfinite(q)):
        raise ValueError("Expected estimated root and encoder positions (50 values)")
    model=_kinematics(root); d=mj.MjData(model)
    d.qpos[:]=q
    mj.mj_kinematics(model,d); mj.mj_camlight(model,d)
    cam=d.cam('g1_head_rgb')
    R=np.diag([1.,-1.,-1.]) @ cam.xmat.reshape(3,3).T
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=-R@cam.xpos
    return dict(root=root,slot=slot,T_camera_rack=T.tolist(),now_s=float(now_s),
                frame_s=float(now_s if frame_s is None else frame_s))

def intrinsics(hw,fovy=42):
    h,w=hw
    f=h*.5/np.tan(np.deg2rad(.5*fovy))
    return np.array([[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1.]])

def _project(x,T,K):
    a=(x@T[:3,:3].T+T[:3,3])@K.T
    return a[:,:2]/np.maximum(a[:,2:3],1e-5)

@lru_cache(8)
def _cad(filename):
    raw=np.fromfile(filename,offset=84,dtype=[('normal','<f4',(3,)),('xyz','<f4',(3,3)),('tag','<u2')])
    v=raw['xyz'].astype(float)
    # Uniform area sampling, including rims. The tree receives all surfaces.
    n=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
    a=np.linalg.norm(n,axis=1)
    rng=np.random.default_rng(1437)
    k=rng.choice(len(v),110000,p=a/a.sum())
    V=np.einsum('nij,ni->nj',v[k],rng.dirichlet([1.,1.,1.],len(k)))
    return V,n[k]/a[k,None],cKDTree(V)

def _inputs(spec):
    root=spec['root'];slots,parts=_design(root)
    s=slots[spec['slot']];p=spec.get('cad',parts[s['part']])
    path=str(Path(root)/p['visual'])
    return s,p,path,np.asarray(spec['T_camera_rack'],float)

def _roi(shape,s,T,K):
    h,w=shape
    _,y,z=s['pos'];_,width,height=s['size']
    corners=np.array([[0,y+j*width/2,z+k*height/2] for j,k in [(-1,-1),(-1,1),(1,1),(1,-1)]])
    if np.min((corners@T[:3,:3].T+T[:3,3])[:,2])<.02:return None
    uv=_project(corners,T,K)
    x0,y0=np.maximum(np.floor(uv.min(0)),0).astype(int)
    x1,y1=np.minimum(np.ceil(uv.max(0)),[w-1,h-1]).astype(int)
    if x1-x0<12 or y1-y0<12:return None
    return x0,y0,x1,y1,uv

def mask_points(rgb,depth,s,T,K,wall_band=0.):
    """Keep measured samples inside the mouth, excluding known planar supports.
    wall_band also drops samples within that distance of both lateral mouth edges."""
    h,w=depth.shape
    roi=_roi((h,w),s,T,K)
    mask=np.zeros((h,w),bool)
    if roi is None:return mask,np.empty((0,3))
    x0,y0,x1,y1,_=roi
    v,u=np.mgrid[y0:y1+1,x0:x1+1].reshape(2,-1)
    z=depth[v,u]
    ok=np.isfinite(z)&(z>.06)&(z<3.)
    v,u,z=v[ok],u[ok],z[ok]
    C=np.column_stack([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z])
    P=(C-T[:3,3])@T[:3,:3]
    _,yc,zc=s['pos']; _,wid,height=s['size']
    hang=s['mode']=='hang'
    keep=(P[:,0]>.002)&(P[:,0]<.24)&(abs(P[:,1]-yc)<wid/2-max(.005 if hang else .003,wall_band))
    keep&=(P[:,2]>(zc-height/2+.0035+(.008 if hang else 0)))&(P[:,2]<zc+height/2-.003)
    mask[v[keep],u[keep]]=True
    return mask,P[keep]

def _fit(P,path,s,p):
    V,N,tree=_cad(path)
    # Retain both thin rims and broad surfaces without overwhelmingly weighting distant panels.
    Q=P[np.linspace(0,len(P)-1,min(len(P),620)).astype(int)]
    l,w,h=np.asarray(p["size_m"])
    _,yc,zc=s['pos']
    hangs=s['mode']=='hang'
    floor=s['floor_m']+(.008 if hangs else 0.)
    pose0=90 if hangs else 0
    # Part coordinate origin is the AABB centre. Estimate insertion depth from the observed rim.
    tx=np.percentile(P[:,0],.25)+l/2
    heads=[]
    for roll in ([-23,-13,0,13,23] if hangs else [-6,0,6]):
        R=Rotation.from_euler('x',pose0+roll,degrees=True).as_matrix()
        Q0=V[::15]@R.T
        left=Q0[Q0[:,0]<(np.percentile(Q[:,0],99)-tx+.002),1]
        if not len(left):continue
        guess=np.median(Q[:,1])-np.median(left)
        half=s['size'][1]/2
        lo=yc-half-Q0[:,1].min()
        hi=yc+half-Q0[:,1].max()
        ty=np.clip(guess,min(lo,hi),max(lo,hi))
        # Seed the lateral search across the physical mouth gap as well as the
        # median-based guess. The median alone selected a wrong basin at S27/S30.
        lateral=h if hangs else w  # a hanging part is rolled 90 degrees about x
        gap=max(0.,(s['size'][1]-lateral)/2)
        for t in [ty,yc,yc-gap,yc+gap]:
            x=np.array([tx,t,floor-Q0[:,2].min()])
            for step in range(17):
                A=(Q-x)@R
                dist,j=tree.query(A)
                B=V[j];normals=N[j]@R.T
                pred=B@R.T+x; delta=Q-pred
                # Short, robust point-to-plane updates. Keep weakly observable
                # rotations near the insertion axis, using CAD support bounds.
                J=np.column_stack([normals,np.cross(pred-x,normals)])
                err=np.einsum('ij,ij->i',normals,delta)
                W=1/(1+(dist/(.008 if step<5 else .003))**2)
                damping=np.diag([.18,.18,.18,.003,.007,.007])
                dx=np.linalg.solve(J.T@(J*W[:,None])+damping,J.T@(err*W))
                x+=np.clip(dx[:3],-.006,.006)
                R=Rotation.from_rotvec(np.clip(dx[3:],-.045,.045)).as_matrix()@R
                if np.linalg.norm(dx[:3])<.00002 and np.linalg.norm(dx[3:])<.0002:break
            dist,j=tree.query((Q-x)@R)
            bounds=V[::10]@R.T+x
            side=max(0.,np.max(abs(bounds[:,1]-yc))-half)
            floor_err=abs(bounds[:,2].min()-floor)
            ceiling=max(0.,np.max(bounds[:,2])-s['floor_m']-s['size'][2])
            tilt=np.linalg.norm(R[1:,0])
            score=np.mean(np.minimum(dist,.008))+.35*floor_err+.65*(side+ceiling)+.002*tilt
            heads.append((score,x,R,dist,side,floor_err,ceiling))
    if not heads:return None
    score,x,R,dist,side,zerr,ceiling=min(heads,key=lambda item:item[0])
    A=np.eye(4);A[:3,:3]=R;A[:3,3]=x
    metrics=dict(median_mm=float(np.median(dist)*1000),inlier_fraction=float((dist<.003).mean()),
                 support_error_mm=float(zerr*1000),side_error_mm=float(side*1000),top_error_mm=float(ceiling*1000))
    metrics.update(_observability(Q,x,R,V,N,tree))
    return A,metrics

OBS_SIGMA_Y_MM=4.
OBS_SPLIT_MM=8.

def _split_disagreement_mm(P,path,s,p):
    """Translation disagreement between fits on the two lateral halves of P, or None."""
    med=np.median(P[:,1])
    poses=[]
    for half in (P[P[:,1]<med],P[P[:,1]>=med]):
        if len(half)<70:return None
        res=_fit(half,path,s,p)
        if res is None:return None
        poses.append(res[0])
    # Full translation norm (conservative): disagreement in x or z also refuses the pose.
    return float(1000*np.linalg.norm(poses[0][:3,3]-poses[1][:3,3]))

def _observability(Q,x,R,V,N,tree,noise=.0006):
    """1-sigma translation and rotation uncertainty of the converged fit.

    Point-to-plane information from the inlier samples at the final pose, scaled by
    the depth noise. Large values along the lateral (y) or insertion (x) axis mean the
    visible surface does not constrain that direction, so the pose is refused.
    """
    dist,j=tree.query((Q-x)@R)
    inl=dist<.003
    if inl.sum()<6:
        # Finite sentinel: results are serialised with allow_nan=False. Any value this large is refused.
        return dict(sigma_x_mm=1e6,sigma_y_mm=1e6,sigma_z_mm=1e6,sigma_rot_deg=1e6)
    B=V[j[inl]];normals=N[j[inl]]@R.T;pred=B@R.T+x
    J=np.column_stack([normals,np.cross(pred-x,normals)])
    H=J.T@J+1e-9*np.eye(6)
    sig=np.sqrt(np.diag(np.linalg.inv(H)))*noise
    return dict(sigma_x_mm=float(sig[0]*1000),sigma_y_mm=float(sig[1]*1000),sigma_z_mm=float(sig[2]*1000),
                sigma_rot_deg=float(np.degrees(np.linalg.norm(sig[3:]))))

def estimate(rgb,depth_m,spec):
    """Return a camera-frame pose only when a measured, supported fit survives rejection."""
    tic=perf_counter()
    base=dict(ok=False,T_camera_part=None,confidence=0.,frame_s=float(spec['frame_s']),source='G1 head',
              method='depth CAD registration' if depth_m is not None else 'RGB edges')
    def done(reason):
        return dict(base,reason=reason,elapsed_ms=round((perf_counter()-tic)*1000,3))
    age=float(spec['now_s'])-float(spec['frame_s'])
    if not 0<=age<=.150:return done('stale frame')
    if rgb.ndim!=3 or rgb.shape[2]!=3 or rgb.dtype!=np.uint8:return done('malformed camera image')
    s,p,path,T=_inputs(spec)
    K=np.asarray(spec.get('K',intrinsics(rgb.shape[:2])))
    roi=_roi(rgb.shape[:2],s,T,K)
    if roi is None:return done('slot out of view')
    if depth_m is None:
        import cv2
        x0,y0,x1,y1,_=roi
        patch=rgb[y0:y1,x0:x1]
        edge=cv2.Canny(cv2.cvtColor(patch,cv2.COLOR_RGB2GRAY),40,100)
        base['edge_pixels']=int(np.count_nonzero(edge))
        return done('RGB alone cannot certify insertion depth' if base['edge_pixels']>=25 else 'insufficient edges')
    if depth_m.shape!=rgb.shape[:2]:return done('unaligned depth')
    # Pass 1 is the default mouth mask. Pass 2 also removes the lateral mouth walls.
    # Both passes use the same gates, and metrics always come from the pass that is reported.
    reason='insufficient visible surface'
    for band in (0.,WALL_BAND_M):
        mask,P=mask_points(rgb,depth_m,s,T,K,band)
        if len(P)<70:
            if not band:
                base['points']=len(P);reason='insufficient visible surface'
            continue
        # Metrics are reset only when this pass actually runs, so a reported reason always matches its metrics.
        for key in ('median_mm','inlier_fraction','support_error_mm','side_error_mm','top_error_mm',
                    'sigma_x_mm','sigma_y_mm','sigma_z_mm','sigma_rot_deg','split_mm'):
            base.pop(key,None)
        base.update(points=len(P),confidence=0.)
        res=_fit(P,path,s,p)
        if res is None:
            reason='no supported pose';continue
        A,m=res
        base.update(m)
        conf=m['inlier_fraction']*np.exp(-.2*m['median_mm']-.08*m['support_error_mm'])
        base['confidence']=round(float(conf),5)
        if (conf<.45 or max(m['side_error_mm'],m['top_error_mm'])>2.5 or m['support_error_mm']>4.5):
            reason='weak CAD match or unstable support';continue
        # Observability refusal. Lateral uncertainty and the disagreement between refits on
        # the two lateral halves of the visible surface. Chosen on dev draws, where it is conservative.
        if m['sigma_y_mm']>OBS_SIGMA_Y_MM:
            reason='observability refused: lateral uncertainty';continue
        split=_split_disagreement_mm(P,path,s,p)
        base['split_mm']=split
        if split is None:
            reason='observability refused: too few points for the split check';continue
        if split>OBS_SPLIT_MM:
            reason='observability refused: half-surface fits disagree';continue
        base.update(ok=True,T_camera_part=(T@A).tolist(),wall_band_m=band)
        return done('registered')
    return done(reason)

