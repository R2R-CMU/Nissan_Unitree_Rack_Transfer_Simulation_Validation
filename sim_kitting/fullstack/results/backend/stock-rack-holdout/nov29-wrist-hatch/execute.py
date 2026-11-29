import fcntl,json,os,subprocess,sys,time
from pathlib import Path
study=Path(__file__).resolve().parent; p=json.loads((study/(sys.argv[2] if len(sys.argv)>2 else 'protocol.json')).read_text());key=sys.argv[1];root=Path.home()/'.local/share/reel-to-real';tree=root/p[key+'_tree'];runs=tree/'sim_kitting/fullstack/results/onboard';lease=Path.home()/'.cache/reel-to-real/onboard-gpu/0'

def run(args):subprocess.run([str(tree/'venv/bin/python'),'-u',*args],cwd=tree,env={**os.environ,'PYTHONPATH':str(tree),'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MUJOCO_GL':'egl'},check=True)

def leased(args):
    while True:
        with lease.open('a') as l:
            try:fcntl.flock(l,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:pass
            else:
                if json.loads((runs/'.station.json').read_text())['status'] not in ('running','rendering','queued'):
                    run(args);return
        time.sleep(2)

if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():leased(['-m','sim_kitting.fullstack.onboard_qualification'])
run(['-c',f'from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_trials import HERE;frozen_revision(HERE/"results/onboard",{p[key]!r})'])
for s in p['seeds']:
    name=f"{p[key]}-{s}-{p['profile']}-s03";d=runs/name
    if not (d/'onboard-score.json').is_file():
        print('Starting full-source trial',name,flush=True)
        leased(['-m','sim_kitting.fullstack.onboard_trials',str(d),'--source','3','--seed',str(s),'--profile',p['profile'],'--cohort',p[key]])
    if not (d/'sensor-replay.json').is_file():run(['-m','sim_kitting.fullstack.onboard_replay',str(d)])
    r=json.loads((d/'sensor-replay.json').read_text());assert r['passed'] and r['max_command_delta']==0
