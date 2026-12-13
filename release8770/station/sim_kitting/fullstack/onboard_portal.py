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
from .onboard_station_recipes import RECIPES, check_recipe_files, installed, repeatable

PROJECT = Path(__file__).resolve().parents[2]
PROFILES = {
    'head-rgb': 'Head RGB',
    'head-rgbd': 'Head RGB + depth',
    'head-wrist-rgbd': 'Head and wrist RGB-D',
}
SLUG = re.compile(r'[a-z0-9][a-z0-9_-]{0,95}')


def result_root():
    return Path(os.environ.get('R2R_ONBOARD_RESULTS', Path(__file__).parent / 'results/onboard'))


def policy_project():
    return Path(os.environ.get('R2R_ONBOARD_PROJECT', PROJECT)).resolve()


@lru_cache(maxsize=2048)
def recorded_json(path, inode, modified, size):
    # Run evidence is committed by atomic rename. A changed file gets its own key.
    return json.loads(path.read_text())


def read(path):
    try:
        if path.name in ('onboard-score.json','summary.json','film-views.json','film-verified.json','policy-head.json','policy-wrist.json'):
            stat=path.stat()
            return recorded_json(path,stat.st_ino,stat.st_mtime_ns,stat.st_size)
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def write(path, values):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as file:
        json.dump(values, file, separators=(',', ':'))
        file.write('\n')
    os.replace(file.name, path)


def persist_status(folder, state):
    """Keep the status of each accepted order after the next team order starts."""
    with (folder/'lifecycle.jsonl').open('a') as stream:
        entry = dict(kind='status', status=state['status'], wall_time=state.get('updated',state['started']))
        if state.get('reason'):
            entry['message'] = state['status']+' · '+state['reason']
        stream.write(json.dumps(entry)+'\n')
        stream.flush()
        os.fsync(stream.fileno())
    write(folder/'station-state.json', state)
    write(result_root()/'.station.json', state)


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
    for directory in (folder/'recordings-final', folder / 'recordings', folder):
        meta = read(directory / 'film-views.json')
        needed = {name: directory / f'film-{name}.mp4' for name in VIEWS}
        if not meta.get('terminal_record') or not meta.get('finite_marker_planes') or not all(name in meta.get('views', {}) for name in VIEWS):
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


def policy_film(folder, score, camera='head'):
    """Serve the exact policy images after their exporter commits the sidecar."""
    if camera not in ('head','wrist') or camera=='wrist' and score.get('profile')!='head-wrist-rgbd':
        return None
    for directory in (folder, folder/'sensors'):
        path=directory/f'policy-{camera}.mp4'
        if not path.is_file():
            continue
        stat=path.stat()
        if not stat.st_size:
            continue
        meta=read(directory/f'policy-{camera}.json')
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
            unaided=sum(1 for part in scored['by_order'] if part.get('accepted') and part.get('operator_intervention') is False)
            yield dict(id='onboard-'+folder.name,
                       label=f"{PROFILES[scored['profile']]} · seed {scored['seed']} · {unaided} of {scored['requested']} placed unaided",
                       views={v:f'/api/whole-body/video/onboard-{folder.name}/{v}' for v in VIEWS},
                       manifest=meta, full=True)


def trial_start(folder, request=None):
    request = read(folder / 'station-request.json') if request is None else request
    if request.get('started'):
        return request['started']
    try:
        return (folder / '.trial-lock').stat().st_mtime
    except FileNotFoundError:
        return None


def report(available=False):
    rows = []
    recipes=installed(policy_project()) if available else {}
    repeat_by_revision={}
    for folder in folders():
        score = read(folder / 'onboard-score.json')
        if score.get('profile') not in PROFILES or 'by_order' not in score:
            continue
        meta, directory = film(folder)
        has_policy_head=bool(policy_film(folder,score))
        has_policy_wrist=bool(policy_film(folder,score,'wrist'))
        version=score.get('provenance',{}).get('code_sha256',{})
        sensors=score.get('provenance',{}).get('vision',{})
        setup=dict(source=version,options=score.get('provenance',{}).get('policy_options',{}),
                   gait=sensors.get('gait'),solver=score.get('solver_capacity','full'))
        revision=hashlib.sha256(json.dumps(setup,sort_keys=True).encode()).hexdigest()[:16]
        audited=score.get('provenance',{}).get('audit_passed') is True
        if audited and revision not in repeat_by_revision:
            repeat_by_revision[revision]=repeatable(score,recipes)
        recipe=repeat_by_revision.get(revision) if audited else None
        unaided=sum(row.get('accepted') is True and row.get('operator_intervention') is False for row in score['by_order'])
        score={**score,'completed_without_help':unaided,
               'full_shipment_without_help':unaided==score['requested']==15 if score['kind']=='shipment' else None,
               'initial_pose':{'robot':score.get('initial_pose',{}).get('robot')},
               'sensors':{k:sensors.get(k) for k in ('proprioception','camera_captures','head_tag_fixes','part_fixes','gait','sonic_tracker_calls')},
               'revision':revision,'fixture_note':score.get('provenance',{}).get('physical_assumptions'),
               'provenance':{k:score.get('provenance',{}).get(k) for k in ('audit_passed','audit_status')}}
        rows.append({**score, 'slug': folder.name, 'started': trial_start(folder), 'modified': (folder/'onboard-score.json').stat().st_mtime,
                     'repeat_recipe':recipe,'repeat_label':RECIPES[recipe].label if recipe else None,
                     'recording': 'onboard-'+folder.name if directory else None,
                     'policy_head':has_policy_head,'policy_wrist':has_policy_wrist,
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


def observer_frame(slug, view, last):
    """Grant a short viewing lease and serve only fresh frames for this active order."""
    state = read(result_root()/'.station.json')
    if (not state.get('observer') or state.get('slug') != slug or
            state.get('status') not in ('queued','running') or view not in ('wide','robot','source','destination','grip','eye')):
        return 410,b'',{}
    folder = locate(slug)/'observer'
    if not folder.is_dir():
        return 204,b'',{}
    watch = folder/('watch-'+view)
    now=time.time()
    try:
        if not watch.exists() or now-watch.stat().st_mtime>.4:
            watch.touch()
        meta=read(folder/(view+'.json'))
        if not meta or now-meta.get('capture_wall_s',0)>1.5 or meta.get('seq')==last:
            return 204,b'',{}
        packet=(folder/(view+'-'+str(int(meta['seq']))+'.jpg')).read_bytes()
    except FileNotFoundError:
        return 204,b'',{}
    return 200,packet,{'X-Observer-Sequence':str(meta['seq']), 'X-Sim-Time':str(meta['sim_s']),
                       'X-Controller-Phase':meta['phase'],'X-Capture-Wall':str(meta['capture_wall_s']),
                       'X-Server-Frame-Age-Ms':str(round(1000*(now-meta['capture_wall_s']),1))}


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
    recipe=body.get('recipe')
    if recipe is not None:
        recipes=installed(policy_project())
        if not isinstance(recipe,str) or recipe not in recipes:
            raise ValueError('This workcell setup is unavailable.')
        check_recipe_files(recipes[recipe])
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
        state=dict(slug=slug, profile=profile, seed=seed, source=source, status='queued', started=time.time(),
                   recipe=recipe,recipe_label=RECIPES[recipe].label if recipe else 'Current station setup')
        state['observer']=os.environ.get('R2R_ONBOARD_OBSERVER')=='1'
        write(folder/'station-request.json',state)
        persist_status(folder,state)
        with (folder/'station.log').open('ab') as log:
            args=[sys.executable,'-u','-m','sim_kitting.fullstack.onboard_portal','--run',slug,'--lock-fd',str(lock.fileno()),
                  '--physics',python,'--blender',blender]
            try:
                subprocess.Popen(args, cwd=PROJECT, stdin=subprocess.DEVNULL,
                                 stdout=log, stderr=subprocess.STDOUT, pass_fds=(lock.fileno(),),
                                 start_new_session=True)
            except OSError as exc:
                persist_status(folder,{**state,'status':'interrupted','updated':time.time(),'reason':str(exc)})
                raise ValueError('The GPU order could not start.')
    return state


def run(slug, blender, lock_fd, physics):
    from .onboard_movies import verify
    from .run_archive import observe_onboard_progress
    folder=locate(slug).resolve()
    base=read(folder/'station-request.json')
    def transition(status, reason=None):
        state={**base,'status':status,'updated':time.time()}
        if reason:
            state['reason']=reason
        persist_status(folder,state)
    try:
        transition('running')
        recipe=base.get('recipe')
        repo=installed(policy_project())[recipe] if recipe else policy_project()
        env={**os.environ,'PYTHONPATH':str(repo),'MUJOCO_GL':'egl'}
        interpreter=repo/'venv/bin/python' if recipe or os.environ.get('R2R_ONBOARD_PROJECT') else physics
        args=[str(interpreter),'-u','-m','sim_kitting.fullstack.onboard_trials',str(folder),
              '--profile',base['profile'],'--seed',str(base['seed']),
              '--cohort','station-'+recipe if recipe else 'station-orders']
        if base['source'] is not None:
            args+=['--source',str(base['source'])]
        viewer=None
        if base.get('observer'):
            viewer=subprocess.Popen([blender,'-u','-m','sim_kitting.fullstack.onboard_observer',str(folder)],
                                    cwd=PROJECT,env={**os.environ,'PYTHONPATH':str(PROJECT)})
        try:
            with observe_onboard_progress(folder):
                subprocess.run(args,cwd=repo,env=env,check=True,pass_fds=(lock_fd,))
        finally:
            if viewer:
                (folder/'observer').mkdir(exist_ok=True)
                (folder/'observer'/'stop').touch()
                try:viewer.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    viewer.terminate()
                    viewer.wait()
        if not (folder/'onboard-score.json').is_file():
            raise RuntimeError('The experiment exited before publishing scored evidence.')
        transition('rendering')
        render(folder, blender)
        verify(folder)
        transition('finished')
    except Exception as exc:
        transition('interrupted', str(exc))
        raise


def resume_recording(slug, blender):
    """Recover the latest completed physical order without adding a new trial."""
    from .onboard_movies import verify
    folder=locate(slug)
    root=result_root()
    with (root/'.station.lock').open('a+b') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        state=read(root/'.station.json')
        if state.get('slug')!=slug or not (folder/'onboard-score.json').is_file():
            raise ValueError('Choose the latest station order with a completed score.')
        persist_status(folder,{**state,'status':'rendering','updated':time.time()})
        try:
            with (folder/'.onboard-film.lock').open('a+b') as film_lock:
                fcntl.flock(film_lock,fcntl.LOCK_EX)
                if not film(folder)[1]:render(folder,blender)
                verify(folder)
        except Exception as exc:
            persist_status(folder,{**state,'status':'interrupted','updated':time.time(),'reason':str(exc)})
            raise
        persist_status(folder,{**state,'status':'finished','updated':time.time()})


def render(folder, blender, yield_to_live=False, scene_cache=None):
    output=folder/'recordings-final'
    output.mkdir(exist_ok=True)
    args=[blender,'-u','-m','sim_kitting.fullstack.blender_recording',str(folder),
          '--output-dir',str(output),'--prefix','film','--fps','25','--width','768','--height','432']
    # MuJoCo generated the two optical replays independently of the Blender meshes.
    prior=folder/'recordings' if (folder/'recordings/film-views.json').is_file() else folder
    original=read(prior/'film-views.json')
    expected=read(folder/'onboard-score.json')
    optical={name:original.get('views',{}).get(name,{}) for name in ('head','eye')}
    if (original.get('terminal_record') and original.get('frame_rate')==25 and
        (not expected.get('accepted') or original.get('controller_confirmation_counter')) and
        original.get('resolution')==[768,486] and
        original.get('trajectory_sha256')==expected.get('provenance',{}).get('trajectory_sha256') and
        all(meta.get('sha256') and (prior/f'film-{name}.mp4').is_file() for name,meta in optical.items())):
        for name,meta in optical.items():
            src=prior/f'film-{name}.mp4'
            st=src.stat()
            if st.st_size!=meta.get('bytes') or movie_digest(src,st.st_mtime_ns,st.st_size)!=meta['sha256']:
                break
        else:
            for name in optical:
                for suffix in ('mp4','render.json'):
                    src=prior/f'film-{name}.{suffix}'
                    dst=output/src.name
                    if src.is_file() and not dst.exists():
                        os.link(src,dst)
            write(output/'film-views.json',{**original,'views':optical,'finite_marker_planes':False})
            args+=['--views','wide,robot,source,destination,grip']
    if yield_to_live:
        args.append('--yield-to-live')
    if scene_cache is None:
        subprocess.run(args,cwd=PROJECT,check=True)
    else:
        from .blender_recording import arguments,export
        export(arguments(args[4:]),scene_cache)
    if not film(folder)[1]:
        raise RuntimeError('A full seven-camera recording has not been verified.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--run')
    group.add_argument('--resume-recording')
    group.add_argument('--render',type=Path)
    parser.add_argument('--blender',required=True)
    parser.add_argument('--physics',default=sys.executable)
    parser.add_argument('--lock-fd',type=int)
    parser.add_argument('--yield-to-live',action='store_true')
    args=parser.parse_args()
    if args.run:
        if args.lock_fd is None:parser.error('A team order requires a shared station lock.')
        run(args.run,args.blender,args.lock_fd,args.physics)
    elif args.resume_recording:
        resume_recording(args.resume_recording,args.blender)
    else:
        render(args.render,args.blender,args.yield_to_live)
