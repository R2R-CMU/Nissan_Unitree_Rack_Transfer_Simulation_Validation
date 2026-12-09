"""Score the depth-based masks against the true segmentation of the active part (scoring only; the mask itself
never uses it). Usage: maskcheck.py <run_dir> <data_dir>"""
import sys, json, numpy as np, mujoco
run,dd=sys.argv[1],sys.argv[2]
m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m); tr=np.load(run+'/trajectory.npz',allow_pickle=True)
ren=mujoco.Renderer(m,360,640); opt=mujoco.MjvOption(); opt.geomgroup[3]=1
MARK=('dot','mark','metro','label','datum','inspection')
for g in range(m.ngeom):
    n=m.geom(g).name or ''
    if n.startswith('part_') and any(k in n for k in MARK): m.geom_group[g]=5
opt.geomgroup[5]=0
for r in json.load(open(dd+'/index.json')):
    z=np.load(f"{dd}/{r['file']}",allow_pickle=True); k=int(r['file'][1:3])
    i=np.where((tr['order_index']==k)&(tr['phase']=='reach_pre'))[0][-1]; d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
    ren.enable_segmentation_rendering(); ren.update_scene(d,camera=r['cam'],scene_option=opt); seg=ren.render().copy(); ren.disable_segmentation_rendering()
    b=m.body(r['part']).id; ids=seg[...,0]; typ=seg[...,1]
    truth=(typ==int(mujoco.mjtObj.mjOBJ_GEOM))&np.isin(ids,[g for g in range(m.ngeom) if m.geom_bodyid[g]==b])
    M=z['mask']; inter=(M&truth).sum(); union=(M|truth).sum()
    print(r['file'],r['part'],'mask',M.sum(),'truth',truth.sum(),'IoU %.2f'%(inter/max(union,1)),'precision %.2f'%(inter/max(M.sum(),1)))
