"""Publish observer footage and original controller views from all six new runs."""
from pathlib import Path
import fcntl
import json
import time
from urllib.request import Request, urlopen
from sim_kitting.fullstack.onboard_movies import verify,verified
from sim_kitting.fullstack.onboard_portal import read,render,policy_film
from sim_kitting.fullstack.onboard_wrist_replay import archive
from sim_kitting.fullstack.blender_priority import interactive_checkpoint

study = Path(__file__).resolve().parent
project = Path.home()/'.local/share/reel-to-real'
root = project/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
lease = Path.home()/'.cache/reel-to-real/onboard-gpu/0'
spec = read(study/'protocol.json'); mount = read(study/'mount-control.json')
trials = [root/f'{cohort}-{seed}-{profile}-s{source:02d}' for cohort,profile in
          [(spec['cohort'],spec['arms'][1]),(mount['cohort'],spec['arms'][0])]
          for source,seed in spec['orders']]
cache = {}
while not all((trial/'onboard-score.json').exists() for trial in trials):time.sleep(3)
for trial in trials:
    while True:
        with lease.open('a') as l:
            try: fcntl.flock(l,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:time.sleep(1);continue
            if read(root/'.station.json').get('status') in ('queued','running','rendering'):
                time.sleep(2);continue
            score=read(trial/'onboard-score.json')
            with (trial/'.onboard-film.lock').open('a') as fl:
                fcntl.flock(fl,fcntl.LOCK_EX)
                if not verified(trial,score):render(trial,str(Path.home()/'.local/share/r2r-blender-4.5/bin/python'),True,cache)
                observer=verify(trial)
            cameras=['head']
            if score['profile']==spec['arms'][1]:
                cameras.append('wrist')
                with (trial/'.wrist-film.lock').open('a') as wl:
                    fcntl.flock(wl,fcntl.LOCK_EX)
                    assert archive(trial,score,interactive_checkpoint(True))
            optic={}
            for name in cameras:
                path=policy_film(trial,score,name)
                assert path is not None, name
                info=read(path.with_suffix('.json'))
                assert info[f'unique_{name}_exposures']==score['provenance']['vision']['camera_captures'][name]
                assert abs(info['duration_s']-score['sim_seconds']) < 1/info['fps']+.002
                optic['policy-'+name]=info
            for key in (*optic.keys(),*observer['sha256'].keys()):
                req=Request('http://100.122.29.80:8770/api/whole-body/video/onboard-'+trial.name+'/'+key,headers={'Range':'bytes=0-1'})
                with urlopen(req,timeout=20) as response:assert response.status==206 and len(response.read(2))==2
            (study/(trial.name+'-films.json')).write_text(json.dumps(dict(trial=trial.name,source=optic,observer=observer,range_status=206),indent=2)+'\n')
            print('Verified recording set',trial.name,list(optic),flush=True)
            break
