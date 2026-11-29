"""Run the preregistered 13-print D08 stance experiment in an isolated frozen tree."""
import fcntl
import json
import time
from pathlib import Path
import shutil
import sys
import tempfile

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/'nov29-head-rgb-min-tags'))
import worker
plan=json.loads((study/'protocol.json').read_text())
def reserved(base, *args):
    # Queue at the lease instead of recontending with both other research workers at
    # every poll. Check the shared operator request again after acquiring the lease.
    while True:
        with worker.lease.open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if json.loads((worker.runs/'.station.json').read_text()).get('status') not in {'queued','running','rendering'}:
                return worker.run(base,*args)
        time.sleep(2)

def tree(arm):
    return worker.deploy / ('onboard-frozen-' + plan[arm])
def run_path(arm,seed):
    return worker.runs / f"{plan[arm]}-{seed}-head-rgb-s08"

def freeze():
    dest=tree('candidate')
    if dest.exists():return
    with tempfile.TemporaryDirectory(dir=worker.deploy) as tmp:
        new=Path(tmp)/'tree'
        shutil.copytree(tree('control'),new,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        code=new/'sim_kitting/fullstack/physics.py'
        text=code.read_text()
        anchor='class RackJob:'
        assert text.count(anchor)==1
        text=text.replace(anchor,(study/'clearance.py').read_text()+'\n\n'+anchor)
        old="        if phase=='insert': goal[0]=-.27+.295*smooth(min(1,self.stage_age/3.0))"
        assert text.count(old)==1
        text=text.replace(old,"""        insert_age=self.stage_age
        if phase=='insert':
            insert_age,hold_x=insertion_clearance(self,self.stage_age)
            goal[0]=-.27+.295*smooth(min(1,insert_age/3.0)) if hold_x is None else hold_x
            if hold_x is not None and self.clearance_hold_age >= 12.:
                self._leg(np.zeros(3))
                self._fail('pillar_clearance_unresolved')
                return""")
        tokens=[("reach=.045*smooth(min(self.stage_age/3.,1.))","reach=.045*smooth(min(insert_age/3.,1.))"),
                ("if self.stage_age>3.65 and advance>.267 and wrist_close:", "if hold_x is None and insert_age>3.65 and advance>.267 and wrist_close:")]
        for a,b in tokens:
            assert text.count(a)==1
            text=text.replace(a,b)
        code.write_text(text)
        (code.parent/'results/onboard-audit.json').unlink(missing_ok=True)
        new.rename(dest)

def main():
    freeze()
    cand=tree('candidate')
    if not (cand/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        reserved(cand,'-m','sim_kitting.fullstack.onboard_qualification')
    worker.run(cand,'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE; frozen_revision(HERE/'results/onboard',"+repr(plan['candidate'])+")")
    for case in plan['cases']:
        for arm in ('control','candidate'):
            folder=run_path(arm,case['seed']);base=tree(arm)
            if not (folder/'onboard-score.json').is_file():
                if folder.exists() and any(folder.iterdir()):raise RuntimeError('Incomplete order retained: '+folder.name)
                reserved(base,'-m','sim_kitting.fullstack.onboard_trials',folder,'--profile',plan['profile'],'--source',8,'--seed',case['seed'],'--cohort',plan[arm])
            if not (folder/'sensor-replay.json').exists():
                worker.run(base,'-m','sim_kitting.fullstack.onboard_replay',folder)
        worker.run(cand,study/'pair.py',run_path('control',case['seed']),run_path('candidate',case['seed']),study/(str(case['seed'])+'.json'))
    for case in plan['cases']:
        for arm in ('control','candidate'):
            folder=run_path(arm,case['seed'])
            receipt=study/(folder.name+'-views.json')
            old=study.parent/'nov29-head-rgb-min-tags/route-subset'/receipt.name
            if not receipt.is_file() and not old.is_file():
                reserved(worker.live,study.parent/'nov29-all-cell-tag-comparison/view.py',folder,receipt)

if __name__=='__main__':main()
