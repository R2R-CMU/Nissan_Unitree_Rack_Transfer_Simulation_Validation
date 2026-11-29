"""Verify the archived head-only runs used as controls, without rerendering or rerunning them."""
from pathlib import Path
import json
from urllib.request import Request,urlopen
from sim_kitting.fullstack.onboard_movies import verify
from sim_kitting.fullstack.onboard_portal import policy_film

study=Path(__file__).parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
spec=json.loads((study/'protocol.json').read_text());out={}
for source,seed in spec['orders']:
    name=f"{spec['cohort']}-{seed}-head-rgbd-s{source:02d}";trial=root/name
    score=json.loads((trial/'onboard-score.json').read_text());head=policy_film(trial,score,'head');assert head
    info=json.loads(head.with_suffix('.json').read_text());assert info['unique_head_exposures']==score['provenance']['vision']['camera_captures']['head']
    review=verify(trial)
    for key in ['policy-head',*review['sha256']]:
        req=Request('http://100.122.29.80:8770/api/whole-body/video/onboard-'+name+'/'+key,headers={'Range':'bytes=0-1'})
        with urlopen(req,timeout=10) as f:assert f.status==206 and len(f.read(2))==2
    out[name]=dict(observer=review,source={'policy-head':info},range_status=206)
(study/'reused-control-movies.json').write_text(json.dumps(out,indent=2)+'\n')
