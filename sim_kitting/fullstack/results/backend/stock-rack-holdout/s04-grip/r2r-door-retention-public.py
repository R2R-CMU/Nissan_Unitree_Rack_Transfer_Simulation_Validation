"""Check the complete evidence set through the station's team address."""
from pathlib import Path
from urllib.request import Request,urlopen
import json,time
root=Path('sim_kitting/fullstack/results/onboard').resolve()
seeds=(1059548187,1497332747)
output=Path('/tmp/r2r-door-retention-public.json')
proof={}
for jobs in (('stock-pilot-am',2105861093),('door-retention-ar',2105861093),('door-retention-ar',3729651088),('stock-door-control',3729651088)):
    for cohort,seed in (jobs,):
        rid=f'{cohort}-{seed}-head-rgbd-s04' ;folder=root/rid;receipt=folder/'recordings-final/film-verified.json'
        until=time.monotonic()+1200
        while not (receipt.is_file() and (folder/'sensor-replay.json').is_file()):
            if time.monotonic()>until:raise TimeoutError(rid)
            time.sleep(4)
        film=json.loads(receipt.read_text());score=json.loads((folder/'onboard-score.json').read_text());sensor=json.loads((folder/'policy-head.json').read_text())
        assert abs(score['sim_seconds']-film['encoded_s'])<1/film['fps']+.005
        assert film['trace_sha256']==score['provenance']['trajectory_sha256']
        for view in ('wide','robot','source','destination','eye','head','grip','policy-head'):
            url=f'http://100.122.29.80:8770/api/whole-body/video/onboard-{rid}/{view}'
            for attempt in range(20):
                try:
                    resp=urlopen(Request(url,headers={'Range':'bytes=0-1'}),timeout=5)
                    assert resp.status==206 and resp.headers.get_content_type()=='video/mp4' and len(resp.read())==2
                    break
                except Exception:
                    if attempt==19:raise
                    time.sleep(4)
        replay=json.loads((folder/'sensor-replay.json').read_text())
        proof[rid]=dict(team_history=f'http://100.122.29.80:8770/history?run={rid}',video_endpoints_return_206=8,
             scoring_seconds=score['sim_seconds'],observer_seconds=film['encoded_s'],fps=film['fps'],frames=film['frames'],
             raw_policy_head=sensor,trace_sha256=film['trace_sha256'],replay=replay,
             grip_notes=score['provenance']['vision'].get('door_grip',[]),result=score['by_order'][0],
             timing=score['provenance']['vision']['events'])
        output.write_text(json.dumps(proof,indent=2)+'\n')
        print(rid,score['accepted'],score['drops'],score['stop'],score['sim_seconds'],flush=True)
