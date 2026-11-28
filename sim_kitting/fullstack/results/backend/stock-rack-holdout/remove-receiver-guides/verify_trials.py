"""Independently replay each sensor/actuator bus and inspect the saved rack contacts."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import Request, urlopen

study = Path(__file__).resolve().parent
project = study.parents[4]
root = project / 'sim_kitting/fullstack/results/onboard'
source = project.parent/'onboard-frozen-stock-pilot-am'
plan = json.loads((study/'protocol.json').read_text())
out = {}

def saved(path):
    return json.loads(path.read_text())

for order in plan['orders']:
    suffix=f"{order['seed']}-head-rgbd-s{order['source']:02d}"
    old=root/(plan['reference_cohort']+'-'+suffix);new=root/(plan['cohort']+'-'+suffix)
    while not (new/'onboard-score.json').exists():
        time.sleep(3)
    score = saved(new/'onboard-score.json')
    if not (new/'sensor-replay.json').exists():
        subprocess.run([sys.executable,'-m','sim_kitting.fullstack.onboard_replay',str(new)],check=True)
    replay=saved(new/'sensor-replay.json')
    assert replay['passed'] and replay['max_command_delta']==0
    movie=saved(new/'policy-head.json')
    assert abs(movie['duration_s']-score['sim_seconds']) < 1/movie['fps']+.002
    route='http://100.122.29.80:8770/api/whole-body/video/onboard-'+new.name+'/policy-head'
    with urlopen(Request(route,headers={'Range':'bytes=0-1'}),timeout=12) as response:
        assert response.status==206 and len(response.read())==2
    evidence = dict(replayed_motor_ticks=replay['ticks'],sensor_exposures=replay['checked_exposures'],
                    max_command_delta=replay['max_command_delta'],blank_camera=replay['dark_camera_replay'],
                    full_head_video_seconds=movie['duration_s'],video_url=route)
    for name,runner,folder in [('original',source,old),('no_guides',project,new)]:
        cmd=[str(runner/'venv/bin/python'),str(study/'approach.py'),'--trace',str(folder)]
        proc=subprocess.run(cmd,cwd=runner,check=True,capture_output=True,text=True,env={**os.environ,'PYTHONPATH':str(runner)})
        evidence[name]=json.loads(proc.stdout)
    out[new.name]=evidence
    report=study/'sensor-and-contact-checks.json';temp=report.with_suffix('.tmp')
    temp.write_text(json.dumps(out,indent=2)+'\n'); temp.replace(report)
    print(new.name, evidence,flush=True)
