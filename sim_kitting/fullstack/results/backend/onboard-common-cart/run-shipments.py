"""Execute one fixed four-case shipment cohort in order; leave the UI the GPU when in use."""
import fcntl,json,subprocess,sys
from pathlib import Path
from sim_kitting.fullstack.onboard_campaign import run_in_slot,frozen_revision
from sim_kitting.fullstack.onboard_trials import HERE,dump,fingerprints
from sim_kitting.fullstack.common_qualification import qualify
root=HERE/'results/onboard'
cohort='common-cart-u'
cases=[(s,p) for s in (901009688,3039584005) for p in ('head-rgbd','head-rgb')]
manifest=root/'common-cart-u-queue.json'
def refresh(stage):
    jobs=[]
    for seed,profile in cases:
        name=f'{cohort}-{seed}-{profile}-shipment';p=root/name;sc=p/'onboard-score.json';status='queued'
        if sc.exists():status='terminal'
        elif (p/'progress.json').exists():status='running'
        jobs.append(dict(run_id=name,seed=seed,profile=profile,status=status,requested=15))
    dump(manifest,dict(cohort=cohort,stage=stage,jobs=jobs,concurrency=1,
        purpose='One fixed full-size cart, same 15 serials and destinations, paired initial conditions per sensor setting. The first operator intervention stops an order.'))
refresh('Qualifying geometry and family skills')
receipt=root/'common-cart-u-qualification.json'
facts=json.loads(receipt.read_text()) if receipt.exists() else {}
if not (facts.get('passed') and facts.get('source_hashes')==fingerprints()):
    qualify()
frozen_revision(root,cohort)
for seed,profile in cases:
    name=f'{cohort}-{seed}-{profile}-shipment'; dest=root/name
    refresh('Running 15-part orders')
    if not (dest/'onboard-score.json').exists():
        lease=Path.home()/'.cache/reel-to-real/onboard-gpu/1'
        with lease.open('a') as slot:
            # A blocking request joins the current queue. Polling three occupied locks
            # can miss the short gap between two runs from the same other campaign.
            fcntl.flock(slot,fcntl.LOCK_EX)
            args=[sys.executable,'-u','-m','sim_kitting.fullstack.onboard_trials',str(dest),
                  '--profile',profile,'--seed',str(seed),'--cohort',cohort]
            subprocess.run(args,check=True,pass_fds=(slot.fileno(),))
    refresh('Running 15-part orders')
    subprocess.run([sys.executable,'-u','-m','sim_kitting.fullstack.onboard_replay',str(dest)],check=True)
    row=json.loads((dest/'onboard-score.json').read_text())
    print(name,{k:row[k] for k in ('requested','attempted','accepted','completed_without_help','drops','stop','sim_seconds')},flush=True)
refresh('Four paired orders scored and independently replayed')
