"""Audit actual fixture and rendered head-camera evidence without supplying data to the controller."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.navigation import TAG_FAMILY
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners

def category(i):
    if 400<=i<=474: return 'workpiece_serial'
    if i in range(300,315) or i in range(330,345):return 'pocket'
    if i in (118,119,120,121):return 'floor'
    if i==30:return 'wall_sign'
    return 'rack_frame'

def missing_ids():
    return ({400+5*p+side for p in range(15) for side in (2,3)} |
            {base+n for base in (300,330) for n in range(15) if n%5 in (1,3)})

def count(xml):
    doc=ET.parse(xml)
    texture={t.get('name'):Path(t.get('file')).name for t in doc.findall('.//texture') if t.get('file')}
    materials={m.get('name'):texture[m.get('texture')] for m in doc.findall('.//material') if m.get('texture') in texture}
    ids=[int(m.group(1)) for g in doc.iter('geom') if (m:=re.fullmatch(r'dock_tag_(\d+)\.png',materials.get(g.get('material'),'')))]
    assert len(ids)==len(set(ids))
    return set(ids)

def physics_signature(xml):
    m=mujoco.MjModel.from_xml_path(str(xml))
    physical=np.flatnonzero((m.geom_contype!=0)|(m.geom_conaffinity!=0))
    h=hashlib.sha256()
    for a in (m.body_mass,m.body_inertia,m.body_pos,m.body_quat,m.body_parentid,m.body_ipos,m.body_iquat,
              m.jnt_type,m.jnt_pos,m.jnt_axis,m.dof_damping,m.dof_armature,m.actuator_gainprm,m.actuator_biasprm,m.qpos0):
        h.update(np.ascontiguousarray(a).tobytes())
    for i in physical:
        h.update(repr((m.geom(i).name,m.body(m.geom_bodyid[i]).name)).encode())
        for a in (m.geom_type,m.geom_pos,m.geom_quat,m.geom_size,m.geom_friction,m.geom_solref,m.geom_solimp,
                  m.geom_contype,m.geom_conaffinity,m.geom_condim):
            h.update(np.ascontiguousarray(a[i]).tobytes())
    return {'nq':m.nq,'nv':m.nv,'nu':m.nu,'contact_geoms':len(physical),'sha256':h.hexdigest()}

def measure(folder):
    ids=count(folder/'scene.xml')
    removed=missing_ids()
    sparse=folder.name.startswith('stock-tags94-')
    survey=set(surveyed_tag_corners())
    fixed=set(i for i in ids if i<400)
    assert fixed==survey if sparse else fixed|{214}==survey
    if sparse:
        assert len(ids)==94 and not (removed&ids or removed&survey)
        from sim_kitting.fullstack.onboard_labels import retained_serial_faces
        for fam in ('lh_upper_b_pillar','upper_hatch_finisher','back_door_finisher'):
            assert [i for i,_ in retained_serial_faces(fam)]==[0,1,4]
    else:assert len(ids)==136 and removed<=ids
    dict0=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    assert np.array_equal(dict0.bytesList,TAG_FAMILY.bytesList)
    # This detector is deliberately unrestricted, to catch any removed ID still present in the rendered images.
    reader=PrintedPartReader().detector
    photo=folder/'sensors';exposures=json.loads((photo/'exposures.json').read_text())
    profile=collections.Counter();frames_with_removed=collections.Counter();id_counts=collections.Counter()
    unknown=collections.Counter();first_proof=None;rgb_digest=hashlib.sha256()
    for row in exposures:
        assert row['camera']=='head' and 'depth' in row
        raw=(photo/row['rgb']).read_bytes()
        image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
        digest=hashlib.sha256(cv2.cvtColor(image,cv2.COLOR_BGR2RGB).tobytes()).hexdigest()
        assert digest==row['rgb_sha256'];rgb_digest.update(bytes.fromhex(digest))
        corners,found,_=reader.detectMarkers(image)
        observed=set(map(int,found.flat)) if found is not None else set()
        id_counts.update(observed);unknown.update(observed-ids)
        profile.update({category(i) for i in observed&ids});frames_with_removed.update({category(i) for i in observed&removed})
        if first_proof is None and observed&removed:
            first_proof=dict(rgb=row['rgb'],t=row['t'],removed_ids=sorted(observed&removed),sha256=digest)
    if sparse:assert not (removed&set(id_counts)),sorted(removed&set(id_counts))
    score=json.loads((folder/'onboard-score.json').read_text());replay=json.loads((folder/'sensor-replay.json').read_text())
    assert replay['passed'] and replay['max_command_delta']==0 and score['provenance']['audit_passed']
    assert score['provenance']['vision']['gait']=='sonic-aisle' or score['provenance']['vision']['gait']
    row=score['by_order'][0]
    return dict(run=folder.name,slots=[row['source'],row['destination']],family=row['family'],seed=score['seed'],
        printed_counts=dict(collections.Counter(map(category,ids))),printed_ids=sorted(ids),runtime_survey_ids=sorted(survey),
        physical=physics_signature(folder/'scene.xml'),seeded_start_sha256=hashlib.sha256(json.dumps(score['initial_pose'],sort_keys=True).encode()).hexdigest(),
        head_frames=len(exposures),rgb_sequence_sha256=rgb_digest.hexdigest(),sensor_frame_classes=dict(profile),
        decoder_counts=dict(id_counts),unexpected_decoder_ids=dict(unknown),frames_with_removed=dict(frames_with_removed),first_removed=first_proof,
        completed=score['completed_without_help'],drops=score['drops'],interventions=score['operator_interventions'],stop=score['stop'],
        seconds=score['sim_seconds'],cycle_if_unaided_s=row['cycle_seconds'] if score['completed_without_help'] else None,
        training_episodes=score['training_episodes'],hardware=score['hardware'],replay=replay,physical_row=row)

if __name__=='__main__':
    import sys
    cv2.setNumThreads(1);folder=Path(sys.argv[1]);out=Path(sys.argv[2]);data=measure(folder)
    out.write_text(json.dumps(data,indent=2));print('Audited',folder.name,'frames',data['head_frames'],'removed',data['frames_with_removed'],flush=True)
