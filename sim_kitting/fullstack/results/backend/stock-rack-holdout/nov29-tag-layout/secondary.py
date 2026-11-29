from pathlib import Path
import fcntl,json,os,subprocess,time
d=Path(__file__).parent; root=Path.home()/'.local/share/reel-to-real'
p=json.loads((d/'secondary-protocol.json').read_text());l=Path.home()/'.cache/reel-to-real/onboard-gpu/1'
for cohort,repo in [(p['cohort'],'onboard-frozen-stock-tags94-ba'),(p['additional_baseline_repeats'],'onboard-frozen-stock-pilot-am')]:
    tree=root/repo;folder=tree/'sim_kitting/fullstack/results/onboard';env={**os.environ,'PYTHONPATH':str(tree),'MUJOCO_GL':'egl','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    def run(args):subprocess.run([str(tree/'venv/bin/python'),'-u',*args],cwd=tree,env=env,check=True)
    run(['-c','from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE;frozen_revision(HERE/"results/onboard",'+repr(cohort)+')'])
    for source,seed in p['pairs']:
        run_id=f'{cohort}-{seed}-head-rgbd-s{source:02d}';dest=folder/run_id
        if not (dest/'onboard-score.json').exists():
            while True:
                with l.open('a') as slot:
                    try:fcntl.flock(slot,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    except BlockingIOError:pass
                    else:
                        if json.loads((folder/'.station.json').read_text())['status'] not in ('queued','running','rendering'):
                            print('Starting',run_id,flush=True)
                            run(['-m','sim_kitting.fullstack.onboard_trials',str(dest),'--source',str(source),'--seed',str(seed),'--profile','head-rgbd','--cohort',cohort])
                            break
                time.sleep(2)
        if not (dest/'sensor-replay.json').exists():run(['-m','sim_kitting.fullstack.onboard_replay',str(dest)])
        assert json.loads((dest/'sensor-replay.json').read_text())['max_command_delta']==0
        run([str(d/'verify_layout.py'),str(dest),str(d/(run_id+'-audit.json'))])
