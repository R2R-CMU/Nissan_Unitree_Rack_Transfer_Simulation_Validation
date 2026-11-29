"""Run isolated qualification, matched orders, replay and the station's eight-view verifier."""
import fcntl,json,os,subprocess,time
from pathlib import Path
here=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real'
tree=root/'onboard-frozen-grip-loss-bf'
live=root/'latency-g7xzu7oS'
storage=live/'sim_kitting/fullstack/results/onboard'
env={**os.environ,'PYTHONPATH':str(tree),'MUJOCO_GL':'egl','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
def run(args, cwd=tree):
    subprocess.run([str(cwd/'venv/bin/python'),'-u',*map(str,args)],cwd=cwd,env={**env,'PYTHONPATH':str(cwd)},check=True)
def reserved(action):
    while True:
        with (Path.home()/'.cache/reel-to-real/onboard-gpu/1').open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError: pass
            else:
                if json.loads((storage/'.station.json').read_text()).get('status') not in ('running','rendering','queued'):
                    return action()
        time.sleep(2)
reserved(lambda:run(['-m','sim_kitting.fullstack.onboard_qualification']))
run(['-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE; frozen_revision(HERE/'results/onboard','grip-loss-bf')"])
cases=[(10,2826597556),(8,2081721030)]
for src,seed in cases:
    folder=storage/f'grip-loss-bf-{seed}-head-rgbd-s{src:02d}'
    if folder.exists() and not (folder/'onboard-score.json').is_file(): raise RuntimeError('Existing partial evidence: '+str(folder))
    if not (folder/'onboard-score.json').exists():
        reserved(lambda:run(['-m','sim_kitting.fullstack.onboard_trials',folder,'--source',src,'--seed',seed,'--profile','head-rgbd','--cohort','grip-loss-bf']))
    run(['-m','sim_kitting.fullstack.onboard_replay',folder])
for src,seed in cases:
    folder=storage/f'grip-loss-bf-{seed}-head-rgbd-s{src:02d}'
    reserved(lambda:run([here.parent/'nov29-all-cell-tag-comparison/view.py',folder,here/(folder.name+'-playback.json')],live))
