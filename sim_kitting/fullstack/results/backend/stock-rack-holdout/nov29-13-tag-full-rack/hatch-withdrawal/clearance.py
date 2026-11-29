"""Offline only. Rebuild original rigid contacts and actual/commanded arm poses at 50 Hz."""
from pathlib import Path
from itertools import product,combinations
from collections import Counter
import json
import hashlib
import sys

import mujoco
import numpy as np

P = Path(__file__).resolve().parent
RUNS = Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
SIGNS = np.array(list(product((-1,1),repeat=3)))
EDGES = [(i,j) for i,j in combinations(range(8),2) if np.count_nonzero(SIGNS[i]!=SIGNS[j])==1]
QUADS = [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
def digest(file):
    with file.open('rb') as stream:return hashlib.file_digest(stream,'sha256').hexdigest()
def mm(x):return round(float(x)*1000,2)
def vector(x):return np.round(np.asarray(x)*1000,2).tolist()
def projected(pts, half):
    """Vertices of box-face polygons clipped against the true shelf footprint."""
    x0,x1,y0,y1 = half
    if pts[:,1].min()>=y0 and pts[:,1].max()<=y1 and pts[:,0].max()<=x1:
        xs=pts[:,0]
        if xs.min()>=x0:return pts
        if xs.max()<x0:return []
        selected=list(pts[xs>=x0])
        for i,j in EDGES:
            if (xs[i]-x0)*(xs[j]-x0)<0:
                selected.append(pts[i]+(pts[j]-pts[i])*(x0-xs[i])/(xs[j]-xs[i]))
        return np.asarray(selected)
    if pts[:,0].max()<x0 or pts[:,0].min()>x1 or pts[:,1].max()<y0 or pts[:,1].min()>y1:return []
    selected=[]
    for quad in QUADS:
        poly=list(pts[quad])
        for axis,cut,sign in [(0,x0,1),(0,x1,-1),(1,y0,1),(1,y1,-1)]:
            if not poly:break
            nxt=[]
            for a,b in zip(poly,poly[1:]+poly[:1]):
                da,db=(a[axis]-cut)*sign,(b[axis]-cut)*sign
                if da>=0:nxt.append(a)
                if da*db<0:nxt.append(a+(b-a)*da/(da-db))
            poly=nxt
        selected+=poly
    return np.asarray(selected)
def measure(run,group):
    folder=RUNS/run
    score=json.loads((folder/'onboard-score.json').read_text());order=score['by_order'][0]
    replay=json.loads((folder/'sensor-replay.json').read_text())
    assert replay['passed'] and replay['max_command_delta']==0
    assert digest(folder/'trajectory.npz')==score['provenance']['trajectory_sha256']
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); d=mujoco.MjData(m); predicted=mujoco.MjData(m)
    s=order['source']; p=m.body(f'part_{s:02d}').id; rack=m.body('source_cart').id
    floor=m.geom(f'source_cell{s:02}_shelf').id
    roof=m.geom(f'source_cell{s:02}_roof' if s<=5 else f'source_cell{s-5:02}_shelf').id
    front_beam=m.geom('source_crossmember_0_1').id
    site=m.site('grasp_center').id;boss=m.geom(f'part_{s:02}_grasp_face').id
    ids=[g for g in range(m.ngeom) if m.geom_bodyid[g]==p and m.geom_contype[g]!=0]
    assert all(m.geom_type[g]==mujoco.mjtGeom.mjGEOM_BOX for g in ids)
    fingers=[m.body(i).name for i in m.geom_bodyid]
    wrist=[i for i,b in enumerate(fingers) if b.startswith(('right_hand_','right_wrist_')) and m.geom_contype[i]]
    arm=np.array([i for i in range(m.nu) if m.actuator(i).name.startswith(('right_shoulder','right_elbow','right_wrist'))])
    assert len(arm)==7
    qa=m.jnt_qposadr[m.actuator_trnid[arm,0]]
    with np.load(folder/'trajectory.npz') as a:ph=a['phase']; t=a['time']; poses=a['qpos']
    with np.load(folder/'robot-bus.npz') as a:
        assert np.max(abs(t-a['time']))<1e-6
        cmd=a['command'];enc=a['position']
    ix=np.flatnonzero(ph=='extract')
    out=dict(run=run,group=group,source=s,stop=order['stop'],drop=order['drop'],duration=order['cycle_seconds'],
             score_hash=digest(folder/'onboard-score.json'),scene_hash=digest(folder/'scene.xml'),
             trajectory_hash=score['provenance']['trajectory_sha256'],sensor_replay_passed=True,extraction_ticks=len(ix))
    if not len(ix):return out
    assert np.max(np.abs(poses[ix][:,qa]-enc[ix][:,arm]))<.15
    frames=[]; tool0=part0=None
    for i in ix:
        d.qpos[:]=poses[i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        predicted.qpos[:]=d.qpos;predicted.qpos[qa]=cmd[i,arm];mujoco.mj_kinematics(m,predicted)
        loc=d.geom_xpos[floor]; sz=m.geom_size[floor];footprint=[loc[0]-sz[0],loc[0]+sz[0],loc[1]-sz[1],loc[1]+sz[1]]
        top=loc[2]+sz[2];ceiling=d.geom_xpos[roof,2]-m.geom_size[roof,2]
        # The top-row roof and shelf below share the same footprint as the assigned shelf.
        assert np.max(abs(loc[:2]-d.geom_xpos[roof,:2]))<1e-6 and np.max(abs(sz[:2]-m.geom_size[roof,:2]))<1e-6
        local=SIGNS[None,:,:]*m.geom_size[ids,None,:]
        pts=local@d.geom_xmat[ids].reshape((-1,3,3)).transpose(0,2,1)+d.geom_xpos[ids,None,:]
        z=[box[:,2] for g in pts if len(box:=projected(g,footprint))]
        tip=d.site_xpos[site].copy();part=d.geom_xpos[boss].copy()
        if tool0 is None:tool0,part0=tip.copy(),part.copy()
        tool_disp=tip-tool0;part_disp=part-part0
        err=predicted.site_xpos[site]-tip
        normals={'thumb':[],'other':[]};contacts={};hand_hits=set()
        for c in d.contact:
            if c.dist>.0005:continue
            a,b=map(int,c.geom);v=np.array(c.frame[:3])
            if a in wrist and m.geom_bodyid[b]==rack:hand_hits.add(m.geom(b).name)
            if b in wrist and m.geom_bodyid[a]==rack:hand_hits.add(m.geom(a).name)
            if m.geom_bodyid[a]!=p:a,b=b,a;v=-v
            if m.geom_bodyid[a]!=p:continue
            if m.geom_bodyid[b]==rack:
                key=m.geom(b).name
                if key not in contacts:contacts[key]=[]
                contacts[key].append(mm(c.pos[0]-footprint[0]))
            if a!=boss:continue
            if fingers[b].startswith('right_hand_thumb'):normals['thumb'].append(v)
            if fingers[b].startswith(('right_hand_index','right_hand_middle')):normals['other'].append(v)
        opposed=any(u@v<-.5 for u in normals['thumb'] for v in normals['other'])
        # The true closest 3D distance is conservative for a hypothetical pure vertical translation.
        hand_roof=min(mujoco.mj_geomDistance(m,d,g,roof,.30,None) for g in wrist)
        beam=d.geom_xpos[front_beam];bsize=m.geom_size[front_beam]
        beamfoot=[beam[0]-bsize[0],beam[0]+bsize[0],beam[1]-bsize[1],beam[1]+bsize[1]]
        zb=[box[:,2] for g in pts if len(box:=projected(g,beamfoot))]
        beam_gap=beam[2]-bsize[2]-max(np.max(v) for v in zb) if zb else None
        hand_beam=min(mujoco.mj_geomDistance(m,d,g,front_beam,.70,None) for g in wrist)
        f=dict(t=round(float(t[i]),3),opposed=opposed,depth_remaining_mm=mm(pts[:,:,0].max()-footprint[0]),floor_mm=mm(min(np.min(val) for val in z)-top) if z else None,
               ceiling_mm=mm(ceiling-max(np.max(val) for val in z)) if z else None,
               part_to_front_beam_mm=mm(beam_gap) if beam_gap is not None else None,hand_to_front_beam_mm=mm(hand_beam),
               hand_ceiling_distance_mm=mm(hand_roof),arm_cmd_minus_actual_xyz_mm=vector(err),actual_hand_travel_xyz_mm=vector(tool_disp),
               actual_pickup_face_travel_xyz_mm=vector(part_disp),face_minus_hand_travel_xyz_mm=vector(part_disp-tool_disp),
               source_contacts_x_from_lip_mm={k:[min(v),max(v)] for k,v in contacts.items()},hand_rack_contact=sorted(hand_hits))
        frames.append(f)
    out.update(floor_z_m=round(float(top),4),roof_z_m=round(float(ceiling),4),
               shelf_front_x_m=round(float(footprint[0]),4),front_crossbeam_x_m=list(np.round(beamfoot[:2],4)),
               front_crossbeam_underside_z_m=round(float(beam[2]-bsize[2]),4),frames=frames)
    return out
if __name__=='__main__':
    cases=json.loads((P.parent/'protocol.json').read_text())['cases']
    source=sorted(c for c in (x['source'] for x in cases) if c%3==0)
    selected=[]
    for src in source:
        seed=next(x['seed'] for x in cases if x['source']==src)
        for key,profile,group in [('stock-noparttag-bb','head-rgb','RGB49'),('stock-route-sparse-bk','head-rgb','RGB13')]+(
            [('stock-noparttag-bb','head-rgbd','depth49'),('stock-hatch-preload-bq','head-rgbd','preload49')] if src in (3,9,12) else []):
            selected.append((f'{key}-{seed}-{profile}-s{src:02}',group))
    from concurrent.futures import ProcessPoolExecutor
    (P/'traces').mkdir(exist_ok=True)
    with ProcessPoolExecutor(4) as pool:
        jobs=[(run,pool.submit(measure,run,group)) for run,group in selected]
        for run,job in jobs:
            out=job.result()
            (P/'traces'/f'{run}.json').write_text(json.dumps(out,separators=(',',':'),allow_nan=False)+'\n')
            print(run,out['extraction_ticks'],flush=True)
