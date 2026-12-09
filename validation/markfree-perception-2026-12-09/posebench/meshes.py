"""Export each simulated Nissan part (box-stack bodies part_01..15 of a recorded scene) as a mesh in its body frame,
for mesh-based pose estimation. Marker geoms (coloured dots, metrology points, marks) are left out: the user rules
out marks on parts, so the estimator gets only the part's shape. Usage: meshes.py <scene.xml> <outdir>"""
import sys, json, numpy as np, mujoco, trimesh
scene,out=sys.argv[1],sys.argv[2]
m=mujoco.MjModel.from_xml_path(scene); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
import os; os.makedirs(out,exist_ok=True); info={}
MARK=('dot','mark','metro','label','tag')
for b in range(m.nbody):
    name=m.body(b).name
    if not name.startswith('part_'): continue
    parts=[]; skipped=[]
    for g in range(m.ngeom):
        if m.geom_bodyid[g]!=b: continue
        gn=m.geom(g).name or f'g{g}'
        if any(k in gn.lower() for k in MARK) or m.geom_type[g]!=mujoco.mjtGeom.mjGEOM_BOX: skipped.append((gn,int(m.geom_type[g]))); continue
        T=np.eye(4); T[:3,:3]=d.geom_xmat[g].reshape(3,3); T[:3,3]=d.geom_xpos[g]
        B=np.eye(4); B[:3,:3]=d.xmat[b].reshape(3,3); B[:3,3]=d.xpos[b]
        box=trimesh.creation.box(extents=2*m.geom_size[g]); box.apply_transform(np.linalg.inv(B)@T); parts.append(box)
    mesh=trimesh.util.concatenate(parts); mesh.export(f'{out}/{name}.obj')
    info[name]=dict(boxes=len(parts),skipped=skipped,extents_mm=(mesh.extents*1000).round(1).tolist())
json.dump(info,open(f'{out}/meshes.json','w'),indent=1)
for k,v in info.items(): print(k,v['boxes'],'boxes, skipped',len(v['skipped']),v['extents_mm'],sorted({s[0].rstrip('0123456789') for s in v['skipped']})[:6])
