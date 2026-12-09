"""Build a mesh-based pose-estimation benchmark from recorded orders (no new simulation): for each part attempt,
re-render the head and wrist RGB-D views at the last tick of `reach_pre` (hand still outside the pigeonhole) from
the recorded state, with every marker geom on the parts hidden (no marks on real parts). Saves per sample:
rgb, depth (m), mask, K, camera pose and the TRUE part pose (world and camera frame) for scoring only.
Mask (no simulator segmentation): pixels whose depth differs by > 5 mm from a render of the same view with every
part removed (an empty-rack reference, available on a real cell from the rack's CAD and its registration), kept only
if the back-projected point lies inside the source pigeonhole's volume. Camera pose and pigeonhole volume use the
recorded robot state and rack model (a real system gets them from robot kinematics and rack tags; that error is not
included here). Usage: build.py <run_dir> <outdir> [max_parts]"""
import sys, os, json, numpy as np, mujoco
run,out=sys.argv[1],sys.argv[2]; maxp=int(sys.argv[3]) if len(sys.argv)>3 else 15
os.makedirs(out,exist_ok=True)
m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m)
tr=np.load(run+'/trajectory.npz',allow_pickle=True); ph,oi,q,ss=tr['phase'],tr['order_index'],tr['qpos'],tr['source_slot']
MARK=('dot','mark','metro','label','datum','inspection')
for g in range(m.ngeom):
    n=m.geom(g).name or ''
    if n.startswith('part_') and any(k in n for k in MARK): m.geom_group[g]=5
W,H=640,360; ren=mujoco.Renderer(m,H,W); opt=mujoco.MjvOption(); opt.geomgroup[3]=1; opt.geomgroup[5]=0   # parts are group 3 (as the pipeline's head_camera.py enables)
part_geoms=np.array([g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('part_')])
def render(cam,depth,hide_parts=False):
    if hide_parts: saved=m.geom_rgba[part_geoms,3].copy(); m.geom_group[part_geoms]=5
    ren.update_scene(d,camera=cam,scene_option=opt)
    if depth: ren.enable_depth_rendering()
    img=ren.render().copy(); ren.disable_depth_rendering()
    if hide_parts:
        for g in part_geoms: m.geom_group[g]=5 if any(k in (m.geom(g).name or '') for k in MARK) else 3
    return img
def K_of(cam):
    fovy=m.cam_fovy[m.camera(cam).id]; f=H/2/np.tan(np.radians(fovy)/2); return np.array([[f,0,W/2],[0,f,H/2],[0,0,1.]])
def cam_pose(cam):
    c=m.camera(cam).id; T=np.eye(4); T[:3,:3]=d.cam_xmat[c].reshape(3,3)@np.diag([1,-1,-1]); T[:3,3]=d.cam_xpos[c]; return T   # OpenCV convention (x right, y down, z forward)
rows=[]
for k in range(min(maxp,int(oi.max())+1)):
    w=np.where((oi==k)&(ph=='reach_pre'))[0]
    if not len(w): continue
    i=w[-1]; d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
    ap=tr['active_part'][i]; part=ap if isinstance(ap,str) and str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'
    slot=int(ss[i]); shelf=m.geom(f'source_cell{slot+1:02d}_shelf').id
    Ts=np.eye(4); Ts[:3,:3]=d.geom_xmat[shelf].reshape(3,3); Ts[:3,3]=d.geom_xpos[shelf]; hs=m.geom_size[shelf]
    Tp=np.eye(4); Tp[:3,:3]=d.xmat[m.body(part).id].reshape(3,3); Tp[:3,3]=d.xpos[m.body(part).id]
    for cam in ('g1_head_rgb','grasp_face_depth'):
        rgb=render(cam,False); dep=render(cam,True); empty=render(cam,True,hide_parts=True)
        K=K_of(cam); Tc=cam_pose(cam)
        v,u=np.mgrid[0:H,0:W]; z=dep; X=np.stack([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z,np.ones_like(z)],-1)@Tc.T
        L=X[...,:3]@Ts[:3,:3]-Ts[:3,3]@Ts[:3,:3]   # into the shelf frame
        inside=(np.abs(L[...,0])<hs[0]+.01)&(np.abs(L[...,1])<hs[1]+.01)&(L[...,2]>hs[2]-.005)&(L[...,2]<hs[2]+.17)
        mask=(np.abs(dep-empty)>.005)&inside&(dep<3)
        f=f'{out}/o{k:02d}_{"head" if "head" in cam else "wrist"}.npz'
        np.savez_compressed(f,rgb=rgb,depth=dep.astype(np.float32),mask=mask,K=K,T_cam=Tc,T_part=Tp,T_part_cam=np.linalg.inv(Tc)@Tp,part=part,slot=slot)
        rows.append(dict(file=os.path.basename(f),part=part,slot=slot,cam=cam,mask_px=int(mask.sum())))
json.dump(rows,open(f'{out}/index.json','w'),indent=1); print(len(rows),'samples',[(r['file'],r['mask_px']) for r in rows[:6]])
