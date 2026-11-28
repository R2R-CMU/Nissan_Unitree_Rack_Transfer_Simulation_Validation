"""Check the archived sensors and verify each recording through the team station."""
from pathlib import Path
import json
import subprocess
import sys
import time
from urllib.request import Request, urlopen

from sim_kitting.fullstack.onboard_trials import HERE

study=HERE/'results/backend/stock-rack-holdout'
root=HERE/'results/onboard'
base='http://100.122.29.80:8770'
plan=json.loads((study/'protocol.json').read_text())
checks=[]
for trial in plan['trials']:
    slug=f"{plan['cohort']}-{trial['seed']}-{plan['profile']}-s{trial['source']:02d}"
    folder=root/slug
    while not (folder/'onboard-score.json').is_file():
        time.sleep(3)
    if not (folder/'sensor-replay.json').is_file():
        subprocess.run([sys.executable,'-u','-m','sim_kitting.fullstack.onboard_replay',str(folder)],check=True)
    proof=json.loads((folder/'sensor-replay.json').read_text())
    assert proof['passed'] and proof['max_command_delta']==0
    film=json.loads((folder/'policy-head.json').read_text())
    score=json.loads((folder/'onboard-score.json').read_text())
    assert abs(film['duration_s']-score['sim_seconds'])<=1/film['fps']+.002
    request=Request(base+'/api/whole-body/video/onboard-'+slug+'/policy-head',headers={'Range':'bytes=0-1'})
    with urlopen(request,timeout=20) as response:
        assert response.status==206 and len(response.read(2))==2
    checks.append(dict(run=slug,ticks=proof['ticks'],exposures=proof['checked_exposures'],
                       command_delta=proof['max_command_delta'],dark_stop=proof['dark_camera_replay']['stop'],
                       head_video_seconds=film['duration_s'],http_range=206))
    path=study/'replay-and-films.json'
    temp=path.with_suffix('.pending');temp.write_text(json.dumps(checks,indent=2)+'\n');temp.replace(path)
