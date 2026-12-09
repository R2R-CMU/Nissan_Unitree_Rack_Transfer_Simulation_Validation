"""GraspGen-X mapping check: put the unitree_g1 gripper's own collision mesh (coll_mesh.obj, gripper frame) at
each proposed pose against the tight trim colliders (no table) and the sweep boxes from config.json:
is the gripper clear of the trim, and does trim surface lie inside its closing (sweep) volume?"""
import json,numpy as np,trimesh,mujoco,os
from scipy.spatial.transform import Rotation as Rot
G='/home/r2r/.local/share/r2r-grasp-lib/GraspGenX/ext/gripper_descriptions/gripper_descriptions/assets/x_grippers/unitree_g1'
cfg=json.load(open(G+'/config.json')); cm=trimesh.load(G+'/coll_mesh.obj',force='mesh')
print('coll_mesh bounds',np.round(cm.bounds,3).tolist(),'config bbox',np.round(cfg['bbox'],3).tolist())
z=np.load('ggx/trim_g1_s1.npz'); P=z['poses']
v=trimesh.load('trim_s1.00/visual.stl'); pts,_=trimesh.sample.sample_surface_even(v,40000,seed=2)
sv=cfg['sweep_volume']; ext=np.array(sv['extents']); off=np.array(sv['offset'])
parts=trimesh.graph.split(cm,only_watertight=False) if hasattr(trimesh.graph,'split') else [cm]
hulls=[p.convex_hull for p in cm.split(only_watertight=False)] or [cm.convex_hull]
F='trim_s1.00'; files=sorted(f for f in os.listdir(F) if f.startswith('p') and f.endswith('.obj'))
for i,h in enumerate(hulls): h.export(f'ggx/g{i}.obj')
xml='<mujoco><asset>'+''.join(f'<mesh name="t{i}" file="{os.path.abspath(F+"/"+f)}"/>' for i,f in enumerate(files))+''.join(f'<mesh name="g{i}" file="{os.path.abspath(f"ggx/g{i}.obj")}"/>' for i in range(len(hulls)))+'</asset><worldbody>'
xml+=''.join(f'<geom type="mesh" mesh="t{i}"/>' for i in range(len(files)))
xml+='<body name="grip" mocap="true">'+''.join(f'<geom type="mesh" mesh="g{i}" contype="2" conaffinity="1"/>' for i in range(len(hulls)))+'</body></worldbody></mujoco>'
m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m)
clear=0; inside=[]
for T in P:
    d.mocap_pos[0]=T[:3,3]; d.mocap_quat[0]=Rot.from_matrix(T[:3,:3]).as_quat(scalar_first=True); mujoco.mj_forward(m,d)
    pen=max([-c.dist for c in d.contact[:d.ncon]]+[0]); clear+=pen<.002
    loc=(pts-T[:3,3])@T[:3,:3]; inside.append(int(np.all(np.abs(loc-off)<=ext/2,axis=1).sum()))
inside=np.array(inside)
print('poses',len(P),'gripper clear of trim (<2 mm)',clear,'| trim surface samples inside sweep box: median',int(np.median(inside)),'zero for',int((inside==0).sum()))
