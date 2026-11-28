"""Verify exact recorded sensor and actuator histories; leave operator rendering to its own worker."""
from pathlib import Path
import json
import subprocess
import sys
import time
from urllib.request import Request, urlopen

study=Path(__file__).resolve().parent
base=study.parents[1]/'onboard'
evidence={}
start=time.monotonic()
while time.monotonic()-start<3600:
    pair_file=study/'pairs.json'
    if pair_file.exists():
        pairs=json.loads(pair_file.read_text())
        for pair in pairs['pairs']:
            run=pair['lowered']['run'];f=base/run
            if run in evidence:continue
            if not (f/'sensor-replay.json').is_file():
                subprocess.run([sys.executable,'-m','sim_kitting.fullstack.onboard_replay',str(f)],check=True)
            replay=json.loads((f/'sensor-replay.json').read_text());score=json.loads((f/'onboard-score.json').read_text())
            assert replay['passed'] and replay['max_command_delta']==0.
            movie=json.loads((f/'policy-head.json').read_text())
            assert abs(movie['duration_s']-score['sim_seconds']) <= 1/movie['fps']+.002
            url='http://100.122.29.80:8770/api/whole-body/video/onboard-'+run+'/policy-head'
            with urlopen(Request(url,headers={'Range':'bytes=0-1'}),timeout=15) as response:
                assert response.status==206 and len(response.read(2))==2
            evidence[run]=dict(sensor_exposures=replay['checked_exposures'],controller_ticks=replay['ticks'],max_delta=replay['max_command_delta'],
                               blank_camera=replay['dark_camera_replay'],head_movie_s=movie['duration_s'],head_movie_sha256=movie['sha256'],head_movie=url)
            out=study/'sensor-checks.json';temp=out.with_suffix('.pending');temp.write_text(json.dumps(evidence,indent=2)+'\n');temp.replace(out)
        if len(pairs['pairs'])==pairs['total_scheduled']:break
    time.sleep(3)
