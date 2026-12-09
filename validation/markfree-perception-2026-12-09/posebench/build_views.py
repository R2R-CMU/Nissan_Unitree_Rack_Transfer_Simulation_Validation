"""Extend the mark-free pose benchmark to the two other places the pipeline must locate a part (VIEWS.md):
  hand   - part held in the Dex3 hand: last tick of 'orient_payload' (else 'inspect_load', else mid 'carry').
  placed - part released in its destination pocket: first tick of 'verify_placement' (else last of 'withdraw').
Same rendering as build.py (marks hidden, head + wrist RGB-D, OpenCV camera pose, true part pose for scoring only).
Masks without simulator segmentation:
  hand   - depth differs > 5 mm from a render of the same view with every part removed (on a real robot: the robot
           model posed from its encoders + the known cell), kept within 0.35 m of the hand's grasp site. The hand
           model is exact here, so encoder/calibration error is NOT included.
  placed - depth differs > 5 mm from the empty-rack render, kept inside the destination pocket's volume
           (target_cellNN_shelf; slot from the recording).
Usage: build_views.py <run_dir> <outdir> [max_parts]"""
import sys, os, json, numpy as np, mujoco
run,out=sys.argv[1],sys.argv[2]; maxp=int(sys.argv[3]) if len(sys.argv)>3 else 15
os.makedirs(out,exist_ok=True)
m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m)
tr=np.load(run+'/trajectory.npz',allow_pickle=True); ph,oi,q,ts=tr['phase'],tr['order_index'],tr['qpos'],tr['target_slot']
MARK=('dot','mark','metro','label','datum','inspection')
for g in range(m.ngeom):
    n=m.geom(g).name or ''
    if n.startswith('part_') and any(k in n for k in MARK): m.geom_group[g]=5
W,H=640,360; ren=mujoco.Renderer(m,H,W); opt=mujoco.MjvOption(); opt.geomgroup[3]=1; opt.geomgroup[5]=0
part_geoms=np.array([g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('part_')])
def render(cam,depth,hide_parts=False):
    if hide_parts: m.geom_group[part_geoms]=5
    ren.update_scene(d,camera=cam,scene_option=opt)
    if depth: ren.enable_depth_rendering()
    img=ren.render().copy(); ren.disable_depth_rendering()
    if hide_parts:
        for g in part_geoms: m.geom_group[g]=5 if any(k in (m.geom(g).name or '') for k in MARK) else 3
    return img
def K_of(cam):
    fovy=m.cam_fovy[m.camera(cam).id]; f=H/2/np.tan(np.radians(fovy)/2); return np.array([[f,0,W/2],[0,f,H/2],[0,0,1.]])
def cam_pose(cam):
    c=m.camera(cam).id; T=np.eye(4); T[:3,:3]=d.cam_xmat[c].reshape(3,3)@np.diag([1,-1,-1]); T[:3,3]=d.cam_xpos[c]; return T
gsite=m.site('grasp_center').id
def pick_tick(k,mode):
    if mode=='hand':
        for p,which in (('orient_payload',-1),('inspect_load',-1),('carry','mid')):
            w=np.where((oi==k)&(ph==p))[0]
            if len(w): return w[len(w)//2] if which=='mid' else w[which]
    else:
        w=np.where((oi==k)&(ph=='verify_placement'))[0]
        if len(w): return w[0]
        w=np.where((oi==k)&(ph=='withdraw'))[0]
        if len(w): return w[-1]
    return None
rows=[]
for k in range(min(maxp,int(oi.max())+1)):
    for mode in ('hand','placed'):
        i=pick_tick(k,mode)
        if i is None: continue
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        ap=tr['active_part'][i]; part=ap if isinstance(ap,str) and str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'
        Tp=np.eye(4); Tp[:3,:3]=d.xmat[m.body(part).id].reshape(3,3); Tp[:3,3]=d.xpos[m.body(part).id]
        if mode=='placed':
            slot=int(ts[i]); shelf=m.geom(f'target_cell{slot+1:02d}_shelf').id
            Ts=np.eye(4); Ts[:3,:3]=d.geom_xmat[shelf].reshape(3,3); Ts[:3,3]=d.geom_xpos[shelf]; hs=m.geom_size[shelf]
        for cam in ('g1_head_rgb','grasp_face_depth'):
            rgb=render(cam,False); dep=render(cam,True); empty=render(cam,True,hide_parts=True)
            K=K_of(cam); Tc=cam_pose(cam)
            v,u=np.mgrid[0:H,0:W]; z=dep; X=(np.stack([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z,np.ones_like(z)],-1)@Tc.T)[...,:3]
            if mode=='placed':
                L=X@Ts[:3,:3]-Ts[:3,3]@Ts[:3,:3]
                region=(np.abs(L[...,0])<hs[0]+.01)&(np.abs(L[...,1])<hs[1]+.01)&(L[...,2]>hs[2]-.005)&(L[...,2]<hs[2]+.17)
            else:
                region=np.linalg.norm(X-d.site_xpos[gsite],axis=-1)<.35
            mask=(np.abs(dep-empty)>.005)&region&(dep<3)
            f=f'{out}/{mode}{k:02d}_{"head" if "head" in cam else "wrist"}.npz'
            np.savez_compressed(f,rgb=rgb,depth=dep.astype(np.float32),mask=mask,K=K,T_cam=Tc,T_part=Tp,T_part_cam=np.linalg.inv(Tc)@Tp,
                                part=part,slot=int(ts[i]),mode=mode,phase=str(ph[i]))
            rows.append(dict(file=os.path.basename(f),part=part,mode=mode,phase=str(ph[i]),cam=cam,mask_px=int(mask.sum())))
json.dump(rows,open(f'{out}/index_views.json','w'),indent=1)
print(len(rows),'samples', sum(r['mask_px']>200 for r in rows),'with mask>200px')
