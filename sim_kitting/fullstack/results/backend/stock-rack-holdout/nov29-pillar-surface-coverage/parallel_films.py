"""Borrow a research lane when idle to verify recordings of completed physical orders."""
import fcntl
import json
import os
import sys
import time
from pathlib import Path
from run_orders import study,spec,target,worker

def work(lane,borrow):
    lease=worker.lease.parent/str(lane)
    queue=[target(a,c) for c in spec['cases'] for a in ('control','candidate')]
    if lane==2:queue=queue[1::2]+queue[::2]
    if lane==1:queue=queue[::2]+queue[1::2]
    def receipt(folder):
        return study/(folder.name+'-views.json')
    while not all(receipt(run).exists() for run in queue):
        if not any((r/'sensor-replay.json').exists() and not receipt(r).exists() for r in queue):
            time.sleep(3);continue
        with lease.open('a') as line:
            try:fcntl.flock(line,fcntl.LOCK_EX|fcntl.LOCK_NB if borrow else fcntl.LOCK_EX)
            except BlockingIOError:time.sleep(2);continue
            if json.loads((worker.runs/'.station.json').read_text()).get('status') not in ('queued','running','rendering'):
                for run in queue:
                    out=receipt(run)
                    if not (run/'sensor-replay.json').exists() or out.exists():continue
                    with (study/('.'+run.name+'.receipt.lock')).open('a') as order:
                        try:fcntl.flock(order,fcntl.LOCK_EX|fcntl.LOCK_NB)
                        except BlockingIOError:continue
                        if out.exists():continue
                        tmp=out.with_suffix(f'.lane-{lane}.pending')
                        worker.run(worker.live,study.parent/'nov29-all-cell-tag-comparison/view.py',run,tmp)
                        # view.py also takes the canonical .onboard-film.lock and rechecks all movies.
                        tmp.replace(out)
                        break
        time.sleep(3)
if __name__=='__main__':
    lane=int(sys.argv[1]);assert lane in [0,1,2]
    work(lane,borrow=lane!=0)
