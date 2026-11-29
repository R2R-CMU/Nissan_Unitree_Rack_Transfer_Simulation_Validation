"""Qualified stock paired trial execution; team runs have priority."""
from pathlib import Path
import fcntl,json,subprocess,os,time
r=Path.home()/'.local/share/reel-to-real'
study=Path(__file__).resolve().parent; config=json.loads((study/'protocol.json').read_text());lease=Path.home()/'.cache/reel-to-real/onboard-gpu/0'
def launch(folder,args):
    python=folder/'venv/bin/python'
    subprocess.run([str(python),'-u',*args],cwd=folder,env={**os.environ,'PYTHONPATH':str(folder),'MUJOCO_GL':'egl','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},check=True)
def leased(folder,args):
    station=r/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/.station.json'
    while True:
        with lease.open('a') as l:
            try:fcntl.flock(l,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:pass
            else:
                if json.loads(station.read_text())['status'] not in ('queued','running','rendering'):
                    launch(folder,args);return
        time.sleep(2)
for cohort,repo in [(config['new_reduced'],'onboard-frozen-stock-tags94-ba'),(config['new_controls'],'onboard-frozen-stock-pilot-am')]:
    f=r/repo;cfg=f/'sim_kitting/fullstack';onboard=cfg/'results/onboard'
    if not (cfg/'results/onboard-audit.json').exists():leased(f,['-m','sim_kitting.fullstack.onboard_qualification'])
    launch(f,['-c','from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; audit=json.loads((HERE/"results/onboard-audit.json").read_text()); assert audit["passed"] and audit["source_hashes"]==fingerprints(); frozen_revision(HERE/"results/onboard",'+repr(cohort)+')'])
    for source,seed,family in config['starting_sources']:
        dest=onboard/f'{cohort}-{seed}-head-rgbd-s{source:02d}'
        if not (dest/'onboard-score.json').exists():
            print('Starting',dest.name,flush=True)
            leased(f,['-m','sim_kitting.fullstack.onboard_trials',str(dest),'--profile','head-rgbd','--source',str(source),'--seed',str(seed),'--cohort',cohort])
        if not (dest/'sensor-replay.json').exists():
            launch(f,['-m','sim_kitting.fullstack.onboard_replay',str(dest)])
            score=json.loads((dest/'onboard-score.json').read_text())
            replay=json.loads((dest/'sensor-replay.json').read_text())
            assert score['provenance']['audit_passed'] and replay['passed'] and replay['max_command_delta']==0
        print('Verified',dest.name,flush=True)
