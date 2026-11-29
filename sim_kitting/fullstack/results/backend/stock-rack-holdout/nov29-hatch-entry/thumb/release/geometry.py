"""Offline target support and camera visibility at the time of opening."""
import json,sys
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.onboard_replay import camera_frame

folder,output=map(Path,sys.argv[1:])
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
r=json.loads((folder/'work-order.json').read_text())['orders'][1]
piece=m.body(r['serial']).id
prefix=f"target_cell{r['target']+1:02d}_"
shelf=m.geom(prefix+'shelf').id
names=[m.geom(i).name for i in range(m.ngeom)]
supports=[i for i,n in enumerate(names) if n.startswith((prefix+'shelf',prefix+'saddle',prefix+'dunnage'))]
pg=np.flatnonzero((m.geom_bodyid==piece)&(m.geom_contype!=0))
target,rot=target_point(m,piece,r['target'],r['family'])
images=folder/'sensors'
exposures={x['t']:x for x in json.loads((images/'exposures.json').read_text())}
reader=PrintedPartReader()
requested_ids={400+5*r['source']+side for side in (0,1,4)}
with np.load(folder/'trajectory.npz') as tr,np.load(folder/'robot-bus.npz') as bus:
    t,j,ph,q,head=tr['time'],tr['order_index'],tr['phase'],tr['qpos'],bus['head']
rows=[]
for i in np.flatnonzero((j==1)&np.isin(ph,['insert','lower','open','withdraw'])):
    d.qpos[:]=q[i];mujoco.mj_forward(m,d)
    part_pos=d.xpos[piece];wrist=d.site('grasp_center').xpos
    size=m.geom_size[shelf]
    gap=min(mujoco.mj_geomDistance(m,d,int(g),s,.5,None) for g in pg for s in supports)
    near=set(); hand=set(); smodel=[]
    for c in d.contact:
        if c.dist>.0005:continue
        a,b=map(int,c.geom)
        on_first = m.geom_bodyid[a]==piece
        if m.geom_bodyid[b]==piece:a,b=b,a
        if m.geom_bodyid[a]!=piece:continue
        if names[b].startswith(prefix):near.add(names[b])
        if b in supports and (-c.frame[2] if on_first else c.frame[2])>.17:smodel.append(names[b])
        link=m.body(m.geom_bodyid[b]).name
        if link.startswith('right_hand_'):hand.add(link.split('_')[2])
    cam=d.cam('g1_head_rgb');R=cam.xmat.reshape(3,3)
    def project(point):
        v=(point-cam.xpos)@R
        f=180/np.tan(np.radians(m.cam_fovy[cam.id])*.5)
        return [round(320+f*v[0]/(-v[2]),1),round(180-f*v[1]/(-v[2]),1)] if v[2]<0 else None
    row=dict(t=round(float(t[i]),3),phase=str(ph[i]),
             error_local_mm=np.round((local('target',part_pos)-local('target',target))*1000,1).tolist(),
             min_part_to_support_mm=round(1000*gap,1),contact=sorted(near),
             oriented_support_contact=smodel,hand=sorted(hand),
             thumb_and_opposing='thumb' in hand and bool({'index','middle'} & hand),
             target_pixel=project(part_pos),hand_pixel=project(wrist))
    if head[i]>=0:
        f=camera_frame(images,exposures[head[i]])
        _,ids,_=reader.detector.detectMarkers(f.rgb)
        raw=set(map(int,ids.flat)) if ids is not None else set()
        row['exposed']=True
        row['requested_serial_visible']=bool(raw & requested_ids)
    rows.append(row)
def in_image(p):return p is not None and 0<=p[0]<640 and 0<=p[1]<360
summary={}
for name in ('insert','lower','open','withdraw'):
    vals=[x for x in rows if x['phase']==name]
    frames=[x for x in vals if x.get('exposed')]
    if not vals:continue
    summary[name]=dict(start=vals[0],last=vals[-1],frames=len(vals),new_images=len(frames),
                       piece_in_image=sum(in_image(f['target_pixel']) for f in frames),hand_in_image=sum(in_image(f['hand_pixel']) for f in frames),
                       requested_id_images=sum(f['requested_serial_visible'] for f in frames),
                       touching_support_ticks=sum(bool(x['oriented_support_contact']) for x in vals),
                       closest_to_support_mm=min(x['min_part_to_support_mm'] for x in vals))
report=dict(run=folder.name,target_local=local('target',target).tolist(),shelf_top_world_z_m=float(d.geom_xpos[shelf,2]+size[2]),
            shelf_half_extents_m=size.tolist(),support_geoms=[names[i] for i in supports],phase_summary=summary,samples=rows)
output.write_text(json.dumps(report,default=lambda x:x.item(),separators=(',',':'))+'\n')
print({n:(v['new_images'],v['requested_id_images'],v['hand_in_image'],v['touching_support_ticks'],v['closest_to_support_mm']) for n,v in summary.items()})
print('release',summary['open']['start'])
