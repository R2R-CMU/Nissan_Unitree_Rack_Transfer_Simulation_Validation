"""Export the six matched full-source recordings via the shared station's production Blender pipeline."""
import fcntl,json,time,sys
from hashlib import sha256
from pathlib import Path
from urllib.request import Request,urlopen
from sim_kitting.fullstack.onboard_portal import read,render
from sim_kitting.fullstack.onboard_movies import verify,verified
project=Path.home()/'.local/share/reel-to-real'
root=project/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
secondary='--secondary' in sys.argv
lease=Path.home()/'.cache/reel-to-real/onboard-gpu'/('1' if secondary else '0')
study=Path(__file__).resolve().parent
cfg=json.loads((study/'protocol.json').read_text())
runs=[root/f'{cohort}-{seed}-head-rgbd-s{src:02d}' for cohort in (cfg['new_reduced'],cfg['new_controls']) for src,seed,_ in cfg['starting_sources']]
if secondary:
    extra=json.loads((study/'secondary-protocol.json').read_text())
    runs=[root/f'{cohort}-{seed}-head-rgbd-s{src:02d}' for cohort in (extra['cohort'],extra['additional_baseline_repeats']) for src,seed in extra['pairs']]
cache={}
blender=str(Path.home()/'.local/share/r2r-blender-4.5/bin/python')
while not all((f/'onboard-score.json').is_file() for f in runs):time.sleep(3)
for f in runs:
    while True:
        if read(root/'.station.json').get('status') in ('queued','running','rendering'):time.sleep(2);continue
        with lease.open('a') as l:
            try: fcntl.flock(l,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:time.sleep(.5);continue
            if read(root/'.station.json').get('status') in ('queued','running','rendering'):continue
            with (f/'.onboard-film.lock').open('a') as fl:
                fcntl.flock(fl,fcntl.LOCK_EX)
                score=read(f/'onboard-score.json')
                if not verified(f,score):render(f,blender,True,cache)
                proof=verify(f)
                head=read(f/'policy-head.json')
                assert abs(head['duration_s']-score['sim_seconds'])<1/head['fps']+.002
                for key in ('policy-head',*proof['sha256'].keys()):
                    req=Request('http://100.122.29.80:8770/api/whole-body/video/onboard-'+f.name+'/'+key,headers={'Range':'bytes=0-1'})
                    with urlopen(req,timeout=20) as response:assert response.status==206 and len(response.read(2))==2
                (study/(f.name+'-films.json')).write_text(json.dumps(dict(run=f.name,views=proof,policy_head=head,all_views_http_range=206),indent=2))
                print('Verified 7 Blender angles and the original head stream',f.name,flush=True)
        break
