"""Serve measured onboard-only runs and accept one GPU station order at a time."""
import argparse
import fcntl
import hashlib
import json
from functools import lru_cache
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import uuid

from .camera_feed import VIEWS

PROJECT = Path(__file__).resolve().parents[2]
PROFILES = {
    'head-rgb': 'Head RGB',
    'head-rgbd': 'Head RGB + depth',
    'head-wrist-rgbd': 'Head and wrist RGB-D',
    'head-rack-rgbd': 'Head RGB-D and rack cameras',
}
SLUG = re.compile(r'[a-z0-9][a-z0-9_-]{0,95}')


def result_root():
    return Path(os.environ.get('R2R_ONBOARD_RESULTS', Path(__file__).parent / 'results/onboard'))


def policy_project():
    return Path(os.environ.get('R2R_ONBOARD_PROJECT', PROJECT)).resolve()


def read(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def write(path, values):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as file:
        json.dump(values, file, separators=(',', ':'))
        file.write('\n')
    os.replace(file.name, path)


def folders():
    root = result_root()
    if root.is_dir():
        yield from sorted(
            (p for p in root.iterdir() if SLUG.fullmatch(p.name) and p.is_dir() and not p.is_symlink()),
            key=lambda p: p.name,
        )


def locate(slug):
    if not SLUG.fullmatch(slug):
        raise ValueError('Unknown onboard trial.')
    folder = result_root() / slug
    if folder.is_symlink():
        raise ValueError('Unknown onboard trial.')
    return folder


def film(folder):
    """Publish the full synchronized set only after the last video and manifest arrive."""
    for directory in (folder, folder / 'recordings'):
        meta = read(directory / 'film-views.json')
        needed = {name: directory / f'film-{name}.mp4' for name in VIEWS}
        if not meta.get('terminal_record') or not all(name in meta.get('views', {}) for name in VIEWS):
            continue
        if any(not path.is_file() or path.stat().st_size != meta['views'][k].get('bytes') for k, path in needed.items()):
            continue
        source_hash = read(folder / 'summary.json').get('trajectory_sha256')
        if source_hash and meta.get('trajectory_sha256') != source_hash:
            continue
        return meta, directory
    return {}, None


@lru_cache(maxsize=1024)
def movie_digest(path, mtime, size):
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    return digest.hexdigest()


def policy_film(folder, score):
    """Serve the exact policy images after their exporter commits the sidecar."""
    for directory in (folder, folder/'sensors'):
        path=directory/'policy-head.mp4'
        if not path.is_file():
            continue
        stat=path.stat()
        if not stat.st_size:
            continue
        meta=read(directory/'policy-head.json')
        duration=meta.get('duration_s',meta.get('encoded_seconds'))
        rate=meta.get('frame_rate',meta.get('fps'))
        if not all(isinstance(n,(int,float)) and n>0 for n in (duration,rate,meta.get('frames'))):
            continue
        if (meta.get('trajectory_sha256')!=score.get('provenance',{}).get('trajectory_sha256')
            or not meta.get('trajectory_sha256') or abs(duration-score['sim_seconds'])>1/rate+.002
            or abs(duration-meta['frames']/rate)>.002
            or meta.get('sha256')!=movie_digest(path,stat.st_mtime_ns,stat.st_size)):
            continue
        return path
    return None


def library():
    for folder in folders():
        scored = read(folder / 'onboard-score.json')
        if scored.get('profile') not in PROFILES:
            continue
        meta, directory = film(folder)
        if directory:
            yield dict(id='onboard-'+folder.name,
                       label=f"{PROFILES[scored['profile']]} · seed {scored['seed']} · {scored['accepted']} of {scored['requested']} placed",
                       views={v:f'/api/whole-body/video/onboard-{folder.name}/{v}' for v in VIEWS},
                       manifest=meta, full=True)


def report(available=False):
    rows = []
    for folder in folders():
        score = read(folder / 'onboard-score.json')
        if score.get('profile') not in PROFILES or 'by_order' not in score:
            continue
        meta, directory = film(folder)
        has_policy_head=bool(policy_film(folder,score))
        version=score.get('provenance',{}).get('code_sha256',{})
        sensors=score.get('provenance',{}).get('vision',{})
        score={**score,'initial_pose':{'robot':score.get('initial_pose',{}).get('robot')},
               'sensors':{k:sensors.get(k) for k in ('proprioception','camera_captures','head_tag_fixes','part_fixes','gait','sonic_tracker_calls')},
               'revision':hashlib.sha256(json.dumps(version,sort_keys=True).encode()).hexdigest()[:16],
               'provenance':{k:score.get('provenance',{}).get(k) for k in ('audit_passed','audit_status')}}
        rows.append({**score, 'slug': folder.name, 'modified': (folder/'onboard-score.json').stat().st_mtime,
                     'recording': 'onboard-'+folder.name if directory else None,
                     'policy_head':has_policy_head,
                     'frame_count': meta.get('frames'), 'recording_seconds': meta.get('encoded_seconds')})
    rows.sort(key=lambda r:r['modified'], reverse=True)
    return dict(runs=rows, profiles=PROFILES, station=station_status(), can_submit=bool(available))


def station_status():
    state = read(result_root()/'.station.json')
    if state:
        folder=locate(state['slug'])
        state['progress'] = read(folder/'progress.json')
        try:
            state['head_stamp']=str((folder/'live-head.jpg').stat().st_mtime_ns)
        except FileNotFoundError:
            state['head_stamp']=None
        if state.get('status') in ('queued','running','rendering') and not active():
            state['status'] = 'interrupted'
    return state


def active():
    file = result_root()/'.station.lock'
    if not file.exists():
        return False
    with file.open('rb') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_SH|fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        return False


def submit(body, python, blender):
    profile,seed=body.get('profile'),body.get('seed')
    if profile not in PROFILES or type(seed) is not int or not 0 <= seed <= 2**32-1:
        raise ValueError('Choose a sensor setup and a whole-number seed between 0 and 4294967295.')
    source=body.get('source')
    if source is not None and (type(source) is not int or not 1 <= source <= 15):
        raise ValueError('Choose a supplier cell from S01 to S15.')
    root=result_root()
    root.mkdir(parents=True,exist_ok=True)
    with (root/'.station.lock').open('a+b') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('A team order is already running.')
        slug='station-'+uuid.uuid4().hex
        folder=root/slug
        folder.mkdir()
        state=dict(slug=slug, profile=profile, seed=seed, source=source, status='queued', started=time.time())
        write(folder/'station-request.json',state)
        write(root/'.station.json',state)
        with (folder/'station.log').open('ab') as log:
            args=[sys.executable,'-u','-m','sim_kitting.fullstack.onboard_portal','--run',slug,'--lock-fd',str(lock.fileno()),
                  '--physics',python,'--blender',blender]
            try:
                subprocess.Popen(args, cwd=PROJECT, stdin=subprocess.DEVNULL,
                                 stdout=log, stderr=subprocess.STDOUT, pass_fds=(lock.fileno(),),
                                 start_new_session=True)
            except OSError:
                write(root/'.station.json',{**state,'status':'interrupted'})
                raise ValueError('The GPU order could not start.')
    return state


def run(slug, blender, lock_fd, physics):
    folder=locate(slug).resolve()
    base=read(folder/'station-request.json')
    def transition(status):
        state={**base,'status':status,'updated':time.time()}
        write(result_root()/'.station.json', state)
    try:
        transition('running')
        repo=policy_project()
        env={**os.environ,'PYTHONPATH':str(repo),'MUJOCO_GL':'egl'}
        interpreter=repo/'venv/bin/python' if os.environ.get('R2R_ONBOARD_PROJECT') else physics
        args=[str(interpreter),'-u','-m','sim_kitting.fullstack.onboard_trials',str(folder),
              '--profile',base['profile'],'--seed',str(base['seed']),'--cohort','station-orders']
        if base['source'] is not None:
            args+=['--source',str(base['source'])]
        subprocess.run(args,cwd=repo,env=env,check=True,pass_fds=(lock_fd,))
        if not (folder/'onboard-score.json').is_file():
            raise RuntimeError('The experiment exited before publishing scored evidence.')
        transition('rendering')
        render(folder, blender)
        transition('finished')
    except Exception:
        transition('interrupted')
        raise


def render(folder, blender, yield_to_live=False):
    args=[blender,'-u','-m','sim_kitting.fullstack.blender_recording',str(folder),
          '--output-dir',str(folder),'--prefix','film','--fps','25','--width','768','--height','432']
    if yield_to_live:
        args.append('--yield-to-live')
    subprocess.run(args,cwd=PROJECT,check=True)
    if not film(folder)[1]:
        raise RuntimeError('A full seven-camera recording has not been verified.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--run')
    group.add_argument('--render',type=Path)
    parser.add_argument('--blender',required=True)
    parser.add_argument('--physics',default=sys.executable)
    parser.add_argument('--lock-fd',type=int)
    parser.add_argument('--yield-to-live',action='store_true')
    args=parser.parse_args()
    if args.run:
        if args.lock_fd is None:parser.error('A team order requires a shared station lock.')
        run(args.run,args.blender,args.lock_fd,args.physics)
    else:
        render(args.render,args.blender,args.yield_to_live)
