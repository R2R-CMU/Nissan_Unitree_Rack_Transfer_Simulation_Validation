"""Place all 15 digital parts at their specified poses and inspect the original receiving cart."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import mujoco as mj
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point


def load(path):
    return json.loads(path.read_text())


def digest(value):
    return sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()


def cell_geometry(path):
    root=ET.parse(path)
    solids={g.get('name'):dict(g.attrib) for cart in ('target_cart','source_cart')
            for g in root.find(f".//body[@name='{cart}']").findall('geom')
            if g.get('name','').startswith(('source_cell','target_cell')) and g.get('contype','1')!='0'}
    return solids


def update(model,data):
    mj.mj_kinematics(model,data)
    mj.mj_comPos(model,data)
    mj.mj_collision(model,data)


def place(model,data,order,height=0.):
    body=model.body(f"part_{order['source']:02d}").id
    qadr=model.joint(f"part_{order['source']:02d}_free").qposadr.item()
    pos,rot=target_point(model,body,order['destination']-1,order['family'])
    data.qpos[qadr:qadr+3]=pos+[0,0,height/1000]
    mj.mju_mat2Quat(data.qpos[qadr+3:qadr+7],rot.flatten())


def contacts(model,data,order):
    body=model.body(f"part_{order['source']:02d}").id
    rack=model.body('target_cart').id
    prefix=f"target_cell{order['destination']:02d}_"
    pairs={}
    support_points=[]
    for c in data.contact[:data.ncon]:
        ga,gb=c.geom
        if {model.geom_bodyid[ga],model.geom_bodyid[gb]}!={body,rack}:continue
        if model.geom_bodyid[ga]==body:part,fixture,up=ga,gb,-c.frame[2]
        else:part,fixture,up=gb,ga,c.frame[2]
        part_name,fixture_name=model.geom(part).name,model.geom(fixture).name
        pair=(part_name,fixture_name)
        if c.dist<=1e-6:
            depth=max(0.,-float(c.dist)*1000)
            pairs[pair]=max(pairs.get(pair,0.),depth)
            if fixture_name.startswith((prefix+'shelf',prefix+'dunnage',prefix+'saddle')) and up>.8:
                support_points.append(c.pos[:2].copy())
    margin=None
    if len(support_points)>=3:
        hull=cv2.convexHull(np.float32(support_points))
        margin=round(cv2.pointPolygonTest(hull,tuple(data.xipos[body,:2].tolist()),True)*1000,2)
    return dict(pairs=[dict(part=k[0],fixture=k[1],penetration_mm=round(d,4))
                       for k,d in sorted(pairs.items(),key=lambda x:-x[1])],
                upward_support_points=len(support_points),projected_COM_margin_mm=margin)


def audit(root,reference):
    folders=sorted(root.glob('stock-pilot-am-*-head-rgbd-s[0-9][0-9]'))
    baseline=cell_geometry(reference/'scene.xml')
    assert len(baseline)==140
    records=[]
    for folder in folders:
        geom=cell_geometry(folder/'scene.xml')
        assert geom==baseline,folder.name
        row=load(folder/'onboard-score.json')['by_order'][0]
        work=load(folder/'work-order.json')['orders'][0]
        assert (row['source']-1,row['destination']-1,row['family'])==(work['source'],work['target'],work['family'])
        records.append(dict(source=row['source'],destination=row['destination'],family=row['family'],run=folder.name))
    assert sorted(r['source'] for r in records)==sorted(r['destination'] for r in records)==list(range(1,16))
    records.sort(key=lambda o:o['destination'])
    def snap(folder):
        model=mj.MjModel.from_xml_path(str(folder/'scene.xml'))
        return model,mj.MjData(model)
    model,data=snap(reference)
    # Check the independent recorded model's part dimensions and poses against each separate trial via physical component names.
    def particle_sig(model,source):
        bid=model.body(f'part_{source:02d}').id
        gids=np.flatnonzero((model.geom_bodyid==bid)&(model.geom_contype!=0))
        return {model.geom(g).name:[int(model.geom_type[g]),model.geom_size[g].tolist(),model.geom_pos[g].tolist(),model.geom_quat[g].tolist()] for g in gids}
    reference_parts={n:particle_sig(model,n) for n in range(1,16)}
    for record in records:
        candidate,cdata=snap(root/record['run'])
        assert reference_parts[record['source']]==particle_sig(candidate,record['source'])
        place(candidate,cdata,record);update(candidate,cdata)
        record['own_trial_nominal']=contacts(candidate,cdata,record)
        stem=f"target_cell{record['destination']:02d}_"
        shelf=candidate.geom(stem+'shelf');guide=candidate.geom(stem+'dunnage1')
        record['guide_center_above_shelf_mm']=round(float(guide.pos[2]-shelf.pos[2]-shelf.size[2])*1000,2)
        record['separate_saddle_present']=stem+'saddle0' in baseline
    for record in records:place(model,data,record)
    update(model,data)
    for record in records:
        record['original_nominal']=contacts(model,data,record)
        assert record['original_nominal']==record['own_trial_nominal']
        del record['own_trial_nominal']
        pairs=record['original_nominal']['pairs']
        record['peak_nominal_overlap_mm']=max([p['penetration_mm'] for p in pairs],default=0.)
        record['interfering_pairs']=[p for p in pairs if p['penetration_mm']>.5]
    stock=set(model.body(f'part_{n:02d}').id for n in range(1,16))
    body=model.geom_bodyid
    stock_pairs={tuple(sorted([model.body(body[a]).name,model.body(body[b]).name])) for c in data.contact[:data.ncon] for a,b in [c.geom] if body[a] in stock and body[b] in stock and body[a]!=body[b] and c.dist<-0.0005}
    # A 0.25 mm contact probe distinguishes a coincident support surface from a suspended part.
    for record in records:place(model,data,record,-.25)
    update(model,data)
    for record in records:
        record['support_probe_minus_0_25mm']=contacts(model,data,record)
    known=[]
    for run,source in [('inspection-d-1020416611-head-rgbd-s08',8),('inspection-d-1020416611-head-wrist-rgbd-s08',8),('inspection-d-4187464910-head-wrist-rgbd-s02',2),
                       ('insertion-e-2625981690-head-rgb-s05',5)]:
        folder=root/run
        assert cell_geometry(folder/'scene.xml')==baseline
        model,data=snap(folder)
        trace=np.load(folder/'trajectory.npz')
        row=next(o for o in load(folder/'onboard-score.json')['by_order'] if o['source']==source)
        data.qpos[:]=trace['qpos'][-1];update(model,data)
        record=next(r for r in records if r['source']==source)
        assert particle_sig(model,source)==reference_parts[source]
        current=contacts(model,data,record)
        known.append(dict(run=run,source=source,destination=row['destination'],physically_seated=row['accepted'],
                          needs_help=row['operator_intervention'],position_error_mm=row['position_error_mm'],
                          angular_error_deg=row['angular_error_deg'],final_contacts=current))
    return dict(original_rack_reference=reference.name,matched_independent_scenes=len(records),identical_rack_solids=len(baseline),
                rack_shape_hash=digest(baseline),scope='Exact nominal installation pose from target_point and placement_rotation in original independent inspection-D geometry. Compare static intersections to a 0.5 mm reporting threshold (raw values retained). A 0.25 mm downward probe finds support surfaces. Gravity margin is the signed in-plane distance of the center of mass to the polygon of near-vertical supporting contacts. No robot motion, contact forces, placement, release or production geometry validated.',
                assignments=records,all_parts_at_nominal_simultaneously_interpenetrating_pairs=sorted(stock_pairs),physically_seated_original_rack_controls=known)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('result_root',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    ref=a.result_root/'inspection-d-1059548187-head-rgbd-s03'
    a.output.write_text(json.dumps(audit(a.result_root,ref),indent=2)+'\n')
