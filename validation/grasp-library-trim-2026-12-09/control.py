"""Rig control: shapes a Dex3 obviously can hold. (a) a 4.4 mm plate, 120 x 80 mm, 0.3 kg, its centre at the pinch
point, closed with the pinch posture; (b) a 40 mm cylinder, 150 mm long, 0.3 kg, centred on the wrap frame, closed
with the pipeline's wrap posture. Same trial code (no table, weld hold, release, lift, shake)."""
import os,numpy as np,trimesh,collections,validate as V
def make(folder,mesh):
    os.makedirs(folder,exist_ok=True); mesh.export(folder+'/p0000.obj'); mesh.export(folder+'/visual.stl')
plate=trimesh.creation.box([.0044,.08,.12])                     # X thin: pinch axis = X
cyl=trimesh.creation.cylinder(radius=.02,height=.15,sections=48) # axis Z
cyl.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2,[1,0,0]))   # axis along Y
make('ctl_plate',plate); make('ctl_cyl',cyl)
rest=np.eye(4); rest[2,3]=.3
for folder,posture in (('ctl_plate','pinch'),('ctl_cyl','wrap')):
    lab=V.Lab(folder,table=False,mass=.3); lab.verbose=True; out=collections.Counter()
    for dz in (0.,.01,.02,.03):            # pinch point depth from the plate/cylinder centre, along the approach
        T=np.eye(4)
        if folder=='ctl_plate': T[:3,3]=[0,0,-.06+.008+dz]                 # 8 mm + dz in from the plate's lower edge, approach +z
        else: T[:3,:3]=np.c_[[0,0,1],[0,1,0],[-1,0,0]]; T[:3,3]=[dz-.01,0,0]  # across the cylinder, approach toward its axis
        r=V.trial(lab,rest,T,posture=posture,open_approach=(posture=='wrap'))
        print(folder,posture,'depth',dz,r['why'],r.get('failed_at'),r.get('slip_mm'),r.get('turn_deg'),r.get('pad_normal_N'),r.get('settle_mm'))
