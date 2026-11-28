"""Read two complete archived scenes and their policies' calibrated target coordinates."""
import json
import subprocess
from pathlib import Path
from sys import argv

folder=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real'
pair=['onboard-frozen-stock-pilot-am','onboard-frozen-lower-ar']
slugs=['stock-pilot-am-2946971498-head-rgbd-s02','lower-target-ar-2946971498-head-rgbd-s02']
program='''
import json,mujoco,sys
from pathlib import Path
from hashlib import sha256
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.onboard_campaign import *
import numpy as np
f=HERE/'results/onboard'/sys.argv[1];m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));rows=[]
for source,dest in enumerate([1,2,3,5,6,10,7,8,9,13,11,12,4,14,15],start=1):
 fam=('back_door_finisher','lh_upper_b_pillar','upper_hatch_finisher')[(source-1)%3]
 xyz,rot=target_point(m,m.body(f'part_{source:02}').id,dest-1,fam)
 rows.append(dict(source=source,destination=dest,order_slot=cell('target',dest-1).tolist(),evaluation_xyz=xyz.tolist(),evaluation_rot=rot.round(12).tolist()))
cal=surveyed_tag_corners()
print(json.dumps(dict(goals=rows,certificate=json.loads((HERE/'results/onboard-audit.json').read_text())['passed'],scene_hash=sha256((f/'scene.xml').read_bytes()).hexdigest())))
'''
groups=[]
for repo,slug in zip(pair,slugs):
    cwd=root/repo
    result=subprocess.run([str(cwd/'venv/bin/python'),'-c',program,slug],cwd=cwd,capture_output=True,check=True,text=True)
    groups.append(json.loads(result.stdout))
one,two=groups;out=[]
for a,b in zip(one['goals'],two['goals']):
    assert a['evaluation_rot']==b['evaluation_rot']
    for key in ['order_slot','evaluation_xyz']:
        assert all(abs((p-q)-s)<1e-9 for p,q,s in zip(a[key],b[key],[0.,0.,.08]))
    out.append(dict(source=a['source'],destination=a['destination'],policy_shelf_top_z_m=[round(a['order_slot'][2],4),round(b['order_slot'][2],4)],
                    evaluation_center_z_m=[round(a['evaluation_xyz'][2],4),round(b['evaluation_xyz'][2],4)]))
(folder/'height-geometry.json').write_text(json.dumps(dict(scenes=slugs,hashes=[g['scene_hash'] for g in groups],
    pose_checks=out,all_target_planar_coordinates_and_rotations_unchanged=True,delta_height_m=-.080),indent=2)+'\n')
