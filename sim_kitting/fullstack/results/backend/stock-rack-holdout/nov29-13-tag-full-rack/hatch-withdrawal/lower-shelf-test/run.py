"""Independent paired work orders, original fixture, no changes to the station's controller."""
import difflib
import json
import shutil
import sys
import tempfile
import time
import fcntl
from pathlib import Path

p=Path(__file__).resolve().parent
stock=p.parents[2]
sys.path.insert(0,str(stock/'nov29-head-rgb-min-tags'))
import worker
spec=json.loads((p/'protocol.json').read_text())
original=worker.deploy/('onboard-frozen-'+spec['original'])
tree=lambda a:worker.deploy/('onboard-frozen-'+spec[a])
target=lambda a,c:worker.runs/f"{spec[a]}-{c['seed']}-head-rgb-s12"
module=Path('sim_kitting/fullstack/onboard_control.py')
src=(original/module).read_text()
old='    _move_hand = RackJob._move_hand\n'
new='''    def _move_hand(self, target, duration):
        goal = RackJob._move_hand(self, target, duration)
        if self.phase == "extract" and self.part_type == "upper_hatch_finisher" and self.source_slot // 5 == 2:
            ramp = np.clip(self.stage_age / 0.24, 0.0, 1.0)
            goal[2] += 0.010 * ramp * ramp * (3.0 - 2.0 * ramp)
        return goal
'''
assert src.count(old)==1
candidate=src.replace(old,new)
compile(candidate,str(module),'exec')
def freeze():
    for key in ('control','candidate'):
        base=tree(key)
        if not base.is_dir():
            with tempfile.TemporaryDirectory(dir=worker.deploy) as tmp:
                work=Path(tmp)/'tree'
                shutil.copytree(original,work,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
                if key=='candidate':
                    (work/module).write_text(candidate)
                    (work/'sim_kitting/fullstack/results/onboard-audit.json').unlink()
                work.rename(base)
        assert (base/module).read_text()==(candidate if key=='candidate' else src)
    (p/'candidate.patch').write_text(''.join(difflib.unified_diff(src.splitlines(True),candidate.splitlines(True),'a/'+str(module),'b/'+str(module))))
def lease_run(lane,base,*args):
    while True:
        with (worker.lease.parent/str(lane)).open('a') as lease:
            fcntl.flock(lease,fcntl.LOCK_EX)
            if json.loads((worker.runs/'.station.json').read_text()).get('status') not in ('running','queued','rendering'):
                return worker.run(base,*args)
        time.sleep(2)
def main():
    freeze()
    for k in ('candidate','control'):
        base=tree(k)
        if not (base/'sim_kitting/fullstack/results/onboard-audit.json').exists():
            lease_run(0,base,'-m','sim_kitting.fullstack.onboard_qualification')
        check="from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints() and len(surveyed_tag_corners())==49;frozen_revision(HERE/'results/onboard',"+repr(spec[k])+")"
        worker.run(base,'-c',check)
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(2) as queue:
        workers=[queue.submit(run_case,c,lane) for c,lane in zip(spec['cases'],[0,2])]
        for f in workers:f.result()
    films(0)
def run_case(c,lane):
    with (p/(str(c['seed'])+'.case.lock')).open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        for k in c['order']:
            run=target(k,c)
            if not (run/'onboard-score.json').exists():
                if run.is_dir() and any(run.iterdir()):raise RuntimeError('Preserved partial '+run.name)
                lease_run(lane,tree(k),'-m','sim_kitting.fullstack.onboard_trials',run,'--source',12,'--seed',c['seed'],'--profile','head-rgb','--cohort',spec[k])
            if not (run/'sensor-replay.json').exists():worker.run(tree(k),'-m','sim_kitting.fullstack.onboard_replay',run)
            worker.run(tree(k),p/'score.py',run,k)
def films(lane):
    q=[target(a,c) for c in spec['cases'] for a in c['order']]
    if lane==2:q=q[::-1]
    while True:
        remaining=[r for r in q if not (p/(r.name+'-views.json')).exists()]
        if not remaining:return
        for run in remaining:
            if not (run/'sensor-replay.json').exists():continue
            with (p/('.'+run.name+'.receipt.lock')).open('a') as order:
                try:fcntl.flock(order,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:continue
                out=p/(run.name+'-views.json')
                if out.exists():continue
                tmp=out.with_suffix(f'.lane-{lane}.pending')
                lease_run(lane,worker.live,stock/'nov29-all-cell-tag-comparison/view.py',run,tmp)
                tmp.replace(out)
        time.sleep(2)
if __name__=='__main__':
    if len(sys.argv)>1:films(int(sys.argv[1]))
    else:main()
