import hashlib,json,subprocess,sys,time
from pathlib import Path
from xml.etree import ElementTree as ET
from r2r_stock_footing_receipt import inspect

root=Path('sim_kitting/fullstack/results/onboard').resolve()
out=Path('/tmp/r2r-stock-footing-summary.json')
runs=[(cohort,seed) for seed in (1059548187,1497332747) for cohort in ('source-footing-an','stock-footing-control')]
def geom_hash(xml):
    scene=ET.parse(xml)
    geoms=[(e.attrib['name'],e.get('type'), e.get('pos'), e.get('size'), e.get('euler'),e.get('quat'))
           for e in scene.findall('.//geom') if e.get('name','').startswith(('source_cell','target_cell'))]
    return hashlib.sha256(json.dumps(sorted(geoms)).encode()).hexdigest()
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
report={'backend':'MuJoCo Warp / RTX 5090','source_cell':'S03','receiver_cell':'D03','policy_camera':'G1 head RGB-D only','independent_sensor_inputs':['motor encoders','pelvis IMU'],'runs':{}}
for cohort,seed in runs:
    f=root/f'{cohort}-{seed}-head-rgbd-s03'
    for i in range(1200):
        if (f/'sensor-replay.json').exists():break
        time.sleep(2)
    else:raise TimeoutError(str(f))
    row=inspect(f)
    score=json.loads((f/'onboard-score.json').read_text())
    row.update(initial_pose=score['initial_pose'],hardware=score['hardware'],training_episodes=score['training_episodes'],
              rack_geom_hash=geom_hash(f/'scene.xml'),recording=f'http://100.122.29.80:8770/history?run={f.name}',
              full_scene_hash=sha(f/'scene.xml'),source_code_sha256=score['provenance']['code_sha256']['onboard_hatch_withdrawal.py'])
    report['runs'][f.name]=row
    temp=out.with_suffix('.writing')
    temp.write_text(json.dumps(report,indent=2)+'\n');temp.replace(out)
