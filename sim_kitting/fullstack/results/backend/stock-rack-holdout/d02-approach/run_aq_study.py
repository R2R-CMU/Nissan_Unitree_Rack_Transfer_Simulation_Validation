"""Run one matched incoming pair, then two independent full-source orders on slot zero."""
import fcntl,json,sys,subprocess,time,os
from pathlib import Path
from sim_kitting.fullstack.onboard_trials import HERE,fingerprints,policy_options
from sim_kitting.fullstack.onboard_campaign import frozen_revision
study=Path(__file__).resolve().parent
root=HERE/'results/onboard'; cohort='stock-bpillar-aq2';seeds=(2946971498,170171903)
parent=root/'stock-pilot-am-2946971498-head-rgbd-s02'
lease=Path.home()/'.cache/reel-to-real/onboard-gpu/0'
def busy():
    p=root/'.station.json';return p.exists() and json.loads(p.read_text()).get('status') in ('running','rendering','queued')
with (study/'runner.lock').open('a') as token:
    fcntl.flock(token,fcntl.LOCK_EX|fcntl.LOCK_NB)
    audit=json.loads((HERE/'results/onboard-audit.json').read_text())
    assert audit['passed'] and audit['source_hashes']==fingerprints()
    assert policy_options()['original_d03_receiver'] and not policy_options()['hatch_flange_clearance']
    frozen_revision(root,cohort)
    for label,path,command in [
        ('matched baseline',study/'restored-am.json',[str(study/'restore.py'),str(parent),str(study/'restored-am.json'),'--base']),
        ('matched approach',study/'restored-aq.json',[str(study/'restore.py'),str(parent),str(study/'restored-aq.json')]),
        *((str(seed),root/f'{cohort}-{seed}-head-rgbd-s02/onboard-score.json',
           ['-m','sim_kitting.fullstack.onboard_trials',str(root/f'{cohort}-{seed}-head-rgbd-s02'),'--profile','head-rgbd','--seed',str(seed),'--source','2','--cohort',cohort]) for seed in seeds)]:
        if path.exists():continue
        while True:
            if not busy():
                with lease.open('a') as slot:
                    try:fcntl.flock(slot,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    except BlockingIOError:pass
                    else:
                        if not busy():
                            print('Starting',label,flush=True)
                            subprocess.run([sys.executable,'-u',*command],check=True,pass_fds=(slot.fileno(),))
                            break
            time.sleep(2)
    for seed in seeds:
        folder=root/f'{cohort}-{seed}-head-rgbd-s02'
        subprocess.run([sys.executable,'-u','-m','sim_kitting.fullstack.onboard_replay',str(folder)],check=True)
        receipt=json.loads((folder/'sensor-replay.json').read_text());assert receipt['passed'] and receipt['max_command_delta']==0
