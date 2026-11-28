from pathlib import Path
from contextlib import ExitStack
import fcntl,json,os,subprocess,sys,time
from sim_kitting.fullstack.onboard_trials import HERE,fingerprints
from sim_kitting.fullstack.onboard_campaign import frozen_revision
base=HERE/'results/onboard'
seed=901009688
cohort='hatch-withdraw-aj'
name=f'{cohort}-{seed}-head-rgbd-shipment'
folder=base/name
known=base/'hatch-withdraw-aj-1059548187-head-rgbd-s03/onboard-score.json'
prior=json.loads(known.read_text())
audit=json.loads((HERE/'results/onboard-audit.json').read_text())
assert prior['by_order'][0]['accepted'] and prior['provenance']['audit_passed']
assert fingerprints()==prior['provenance']['code_sha256']==audit['source_hashes'] and audit['passed']
frozen_revision(base,cohort)
folder.mkdir(exist_ok=True)
seal=folder/'protocol.json'
protocol={'seed':seed,'profile':'head-rgbd','cohort':cohort,'requested':15,
          'mode':'uninterrupted standard full shipment; first operator-required stops execution',
          'source_reference':known.parent.name,'score_includes_unattempted':True,
          'changes_to_qualified_source':False,'camera':'G1 head RGB-D only',
          'initialization':'standard source and destination sequence, with one randomized scene only',
          'fixture_options':prior['provenance']['policy_options']}
with (folder/'.shipment-queue.lock').open('a+') as queue:
 fcntl.flock(queue,fcntl.LOCK_EX)
 if seal.exists():assert json.loads(seal.read_text())==protocol
 else:seal.write_text(json.dumps(protocol,indent=2)+'\n')
 while not (folder/'onboard-score.json').exists():
  for i in range(4):
   with (Path.home()/f'.cache/reel-to-real/onboard-gpu/{i}').open('a+') as lease:
    try:fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:continue
    print('Acquired GPU lease',i,flush=True)
    args=[sys.executable,'-u','-m','sim_kitting.fullstack.onboard_trials',str(folder),'--profile','head-rgbd','--seed',str(seed),'--cohort',cohort]
    subprocess.run(args,check=True)
    break
  if not (folder/'onboard-score.json').exists():time.sleep(2)
score=json.loads((folder/'onboard-score.json').read_text())
assert score['requested']==15 and len(score['by_order'])==15 and score['provenance']['audit_passed']
assert not score['provenance']['vision']['camera_exposures'].get('wrist',0) if 'camera_exposures' in score['provenance']['vision'] else True
print('COMPLETE',score['attempted'],score['accepted'],score['drops'],score['operator_interventions'],flush=True)
