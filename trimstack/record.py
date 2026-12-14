"""Recoverable offline encoding queue. Never overwrite trial state, erase or stage frames."""
from .job import STORE,read,save,utc
from .replay import blender,render
from pathlib import Path
import fcntl,shutil,traceback,subprocess,sys

def record(f,blend=False,still=False):
    with (f/'encoding.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        try:
            if not (f/'movies.json').exists():
                render(f)
            if blend and not (f/'blender_audit.json').exists():
                if shutil.disk_usage(STORE).free<10*1024**3:raise OSError('Insufficient space for additional Blender archive')
                with (f/'blender.log').open('a') as log:
                    subprocess.run([sys.executable,'-m','trimstack.replay',f.name,'--blender','--still'],stdout=log,stderr=log,check=True)
            save(f/'encoding.json',dict(done=True,finished=utc()))
        except Exception as exc:
            save(f/'encoding.json',dict(done=False,error=str(exc),at=utc()))
            raise

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--blend',action='store_true')
    p.add_argument('runs',nargs='*')
    a=p.parse_args()
    failures=[]
    for f in ([STORE/i for i in a.runs] if a.runs else sorted(STORE.iterdir())):
        if not (f/'trajectory.npz').exists() or not (f/'state.json').exists():continue
        if read(f/'state.json')['state'] in ('running','paused'):continue
        try:record(f,a.blend)
        except Exception:
            traceback.print_exc()
            failures.append(f.name)
    if failures:raise SystemExit(str(failures))

