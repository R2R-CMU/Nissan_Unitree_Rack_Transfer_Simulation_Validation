"""Verify the predeclared upper rack set and measure physical grip after each run."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

from sim_kitting.fullstack.onboard_trials import HERE, fingerprints
from PIL import Image, ImageOps, ImageDraw, ImageFont

study=Path(__file__).resolve().parent
if (study/'contact_reference.py').exists():
    helper=study/'contact_reference.py'
else:
    helper=study.parent/'guide-retention/full-source/verify.py'
spec=importlib.util.spec_from_file_location('contact_reference',helper)
checks=importlib.util.module_from_spec(spec)
spec.loader.exec_module(checks)
plan=json.loads((study/'protocol.json').read_text())
root=HERE/'results/onboard'
read=lambda p:json.loads(p.read_text())
def rack_shape(path):
    doc=ET.parse(path)
    return {g.get('name'):dict(g.attrib) for name in ('target_cart','source_cart')
            for g in doc.find(f'.//body[@name="{name}"]').findall('geom') if '_cell' in g.get('name','')}
baseline=rack_shape(root/plan['reference']/'scene.xml')
out=[]
frames=[]
for order in plan['orders']:
    f=root/f"stock-pilot-am-{order['seed']}-head-rgbd-s{order['source']:02d}"
    while not (f/'onboard-score.json').exists():
        time.sleep(2)
    if not (f/'sensor-replay.json').exists():
        subprocess.run([sys.executable,'-m','sim_kitting.fullstack.onboard_replay',str(f)],check=True)
    score=read(f/'onboard-score.json'); replay=read(f/'sensor-replay.json'); o=score['by_order'][0]
    assert score['provenance']['code_sha256']==fingerprints()
    assert score['provenance']['audit_passed'] and not score['provenance']['vision']['camera_captures'].get('wrist',0)
    assert o['source']==order['source'] and o['destination']==order['destination'] and score['seed']==order['seed']
    assert replay['passed'] and replay['max_command_delta']==0
    assert rack_shape(f/'scene.xml')==baseline and len(baseline)==140
    metrics=checks.check_sim(f)
    metrics.update(family=o['family'],source=o['source'],destination=o['destination'],seed=score['seed'],
                   init_base=score['initial_pose']['robot'],init_part=o['initial_pose'],lift_m=o['lift_m'],
                   drop_travel_m=o['unsupported_descent_m'],physically_released=o['physically_released'],
                   in_assigned_pocket=o['in_assigned_pocket'],cycle_s=o['cycle_seconds'] if o['accepted'] and not o['operator_intervention'] else None,
                   stop_time_s=score['sim_seconds'], run_hardware=score['hardware'], training=score['training_episodes'],
                   sensor_replay={k:replay[k] for k in ('passed','ticks','checked_exposures','max_command_delta','dark_camera_replay')},
                   same_rack_geometries=len(baseline),station=f'http://100.122.29.80:8770/history?run={f.name}',sensor_profile=score['profile'])
    out.append(metrics)
    (study/'results.json').write_text(json.dumps(out,indent=2)+'\n')
    exposures=read(f/'sensors/exposures.json')
    if isinstance(exposures,dict):exposures=exposures['captures']
    target_time=metrics['last_opposed_finger_contact'].get('last_opposed_s',score['sim_seconds']-0.5)
    head=[e for e in exposures if e.get('camera','head')=='head']
    e=min(head,key=lambda row:abs(row['t']-target_time))
    source=f/e['rgb'] if (f/e['rgb']).exists() else f/'sensors'/e['rgb']
    image=Image.open(source).convert('RGB')
    canvas=Image.new('RGB',(480,301),'white');canvas.paste(ImageOps.contain(image,(480,270)),(0,0));draw=ImageDraw.Draw(canvas)
    font=ImageFont.truetype('DejaVuSans.ttf',16)
    draw.text((8,275),f"S{o['source']:02d} to D{o['destination']:02d}  |  G1 head camera at {e['t']:.2f} s",fill='black',font=font)
    frames.append(canvas)
    print('Verified',f.name,metrics['stop'],flush=True)
if len(frames)==4:
    board=Image.new('RGB',(960,602),'white')
    for i,img in enumerate(frames):board.paste(img,(480*(i%2),301*(i//2)))
    board.save(study/'heldout-head.jpg',quality=90)
