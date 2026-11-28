"""Read the team's run archive, including orders that stopped before publishing a score."""
from contextlib import closing
from datetime import datetime
from functools import lru_cache
from pathlib import Path
import fcntl
import json
import re
import sqlite3

from . import onboard_portal as portal
from .camera_feed import VIEWS

BASE = '/api/whole-body/history'
WHOLE_ID = re.compile(r'[a-f0-9]{32}')
BENCH_ID = re.compile(r'bench-([a-f0-9]{32})')
ACTIVE = {'starting', 'queued', 'running', 'paused', 'pausing', 'stopping', 'rendering'}
VIEW_NAMES = {'wide':'Both racks', 'robot':'Follow robot', 'head':'G1 head replay',
              'grip':'Right hand', 'source':'Source rack', 'destination':'Assembly rack',
              'eye':'Docking view', 'policy-head':'Head camera used by controller',
              'policy-wrist':'Wrist camera used by controller'}
FILES = {
    'station-request.json':'Submitted order', 'station-state.json':'Order status',
    'request.json':'Submitted order', 'lifecycle.jsonl':'Run event log',
    'controller-events.jsonl':'Controller phase log', 'station.log':'Station worker log',
    'worker.log':'Worker log', 'worker-error.log':'Worker error log', 'render.log':'Rendering log',
    'onboard-score.json':'Nissan measurements', 'summary.json':'Run summary',
    'watch-state.json':'Station status', 'progress.json':'Last controller update',
    'observer-poses.jsonl':'Observed motion during the run', 'capture-recovery.json':'Recovered camera record',
    'trajectory.npz':'Physics trajectory', 'robot-bus.npz':'Robot sensor and command trace',
    'sensor-replay.json':'Sensor replay check', 'work-order.json':'Robot work order',
}


def mtime(path):
    try:
        return path.stat().st_mtime
    except FileNotFoundError:
        return None


def json_file(path):
    try:
        stat = path.stat()
        return portal.recorded_json(path, stat.st_ino, stat.st_mtime_ns, stat.st_size)
    except (OSError, ValueError):
        return {}


def locked(path):
    try:
        with path.open('rb') as stream:
            fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except BlockingIOError:
        return True
    except FileNotFoundError:
        pass
    return False


def row(key, station, label, status, start, finish, requested, attempted, completed):
    return dict(id=key, station=station, label=label, status=status, started=start, finished=finish,
                requested=requested, attempted=attempted, completed=completed,
                recording_url=None, run_url=None)


def onboard(folder, latest):
    score = json_file(folder/'onboard-score.json')
    req = json_file(folder/'station-request.json')
    if not (score or req or (folder/'.trial-lock').exists()):
        return None
    key = folder.name
    state = json_file(folder/'station-state.json')
    if latest.get('slug') == key and not state:
        state = latest
    profile = score.get('profile') or req.get('profile')
    seed = score.get('seed', req.get('seed'))
    order = next(iter(score.get('by_order', [])), {})
    source = order.get('source', req.get('source'))
    requested = score.get('requested', 1 if req.get('source') else 15 if req else None)
    count = score.get('completed_without_help')
    if count is None and score.get('by_order'):
        count = sum(o.get('accepted') is True and o.get('operator_intervention') is False for o in score['by_order'])
    if score:
        status = 'completed' if count == requested else 'needs_help' if score.get('operator_interventions') else 'failed'
    elif req:
        status = state.get('status', 'interrupted')
        if status in ACTIVE and (latest.get('slug') != key or latest.get('status') == 'interrupted'):
            status = 'interrupted'
    else:
        status = 'running' if locked(folder/'.trial-lock') else 'interrupted'
    label = 'Station order' if req else 'Experiment'
    label += ' · '+ (f'S{source:02d}' if source and requested == 1 else f'{requested} parts' if requested else key)
    if requested == 1 and order.get('destination'):
        label += f" → D{order['destination']:02d}"
    if profile:
        label += ' · '+portal.PROFILES.get(profile, profile)
    if seed is not None:
        label += f' · seed {seed}'
    started = req.get('started') or mtime(folder/'.trial-lock')
    finished = mtime(folder/'onboard-score.json') if score else state.get('updated') if status == 'interrupted' else None
    item = row(key, 'Onboard', label, status, started, finished, requested, score.get('attempted'), count)
    item['run_url'] = '/onboard?trial='+key if score else None
    return item


def whole(directory, key, current):
    folder = directory/key
    terminal = json_file(directory/(key+'.json'))
    request = json_file(folder/'request.json')
    watch = json_file(folder/'watch-state.json')
    summary = json_file(folder/'summary.json') or terminal.get('result', {})
    order = terminal.get('order') or watch.get('order') or request.get('order') or summary
    status = terminal.get('status') or summary.get('status') or watch.get('status') or 'interrupted'
    if current.get('id') == key and current.get('status') in ACTIVE:
        status = current['status']
    elif status in ACTIVE:
        status = 'interrupted'
    if status == 'placed':
        status = 'completed'
    if status == 'operator_required':
        status = 'needs_help'
    requested = summary.get('orders_requested', order.get('count'))
    label = 'Whole body · '+(order.get('part') or f'{requested} parts' if requested else 'Order')
    if order.get('mode') == 'single':
        label += f" · S{order['source']+1:02d} → D{order['target']+1:02d}"
    if order.get('seed') is not None:
        label += f" · seed {order['seed']}"
    return row(key, 'Whole body', label.replace('_',' '), status,
               request.get('started') or request.get('started_at') or watch.get('started_at') or mtime(folder/'scene.xml'),
               None if status in ACTIVE else (mtime(directory/(key+'.json')) or mtime(folder/'summary.json') or watch.get('updated_at')),
               requested, summary.get('orders_attempted'), summary.get('completed'))


def bench(db, key=None):
    if not db or not db.is_file():
        return []
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro', uri=True)) as con:
        query = 'SELECT id,part,status,started,ended FROM runs'
        records = con.execute(query+' WHERE id=?', (key,)) if key else con.execute(query)
        return [row('bench-'+i, 'Bench', 'Bench · '+part.replace('_',' '), status,
                    datetime.fromisoformat(start).timestamp(), datetime.fromisoformat(end).timestamp() if end else None,
                    1, 1, int(status=='completed') if end else None) for i,part,status,start,end in records]


def folder_for(key, directory):
    if WHOLE_ID.fullmatch(key):
        folder = directory/key
        return None if folder.is_symlink() else folder
    return portal.locate(key)


def views_for(item, folder):
    key = item['id']
    if item['station']=='Onboard':
        score = json_file(folder/'onboard-score.json')
        if not score:
            return {}
        names = ['policy-'+cam for cam in ('head','wrist') if portal.policy_film(folder, score, cam)]
        if portal.film(folder)[1]:
            names.extend(VIEWS)
        prefix = 'onboard-'+key
    elif item['station']=='Whole body':
        names = []
        for location in (folder, folder/'recordings'):
            manifest = json_file(location/'film-views.json')
            if manifest.get('views'):
                names = [v for v in VIEWS if v in manifest['views'] and (location/f'film-{v}.mp4').is_file()]
                break
        prefix = key
    else:
        return {}
    return {VIEW_NAMES[v]:f'/api/whole-body/video/{prefix}/{v}' for v in names}


def list_runs(directory, current, db, query='', page=1, size=20, origin='all'):
    latest = portal.station_status()
    rows = [item for folder in portal.folders()
            if (origin != 'team' or (folder/'station-request.json').is_file()) and (item:=onboard(folder,latest))]
    ids = {p.stem for p in directory.iterdir() if (p.is_dir() or p.suffix=='.json')
           and not p.is_symlink() and WHOLE_ID.fullmatch(p.stem)}
    rows.extend(whole(directory,key,current) for key in ids)
    rows.extend(bench(db))
    terms = query.lower().split()
    if terms:
        rows = [r for r in rows if all(term in ' '.join((r['label'], r['id'], r['station'], r['status'])).lower() for term in terms)]
    rows.sort(key=lambda r:(r['started'] or r['finished'] or 0,r['id']), reverse=True)
    start = (page-1)*size
    page_rows = rows[start:start+size]
    for item in page_rows:
        if item['station']!='Bench':
            item['recording_url'] = next(iter(views_for(item,folder_for(item['id'],directory)).values()),None)
    return dict(runs=page_rows,total=len(rows),page=page,size=size)


def event(message, wall=None, sim=None):
    return dict(message=message, time=wall, sim_seconds=sim)


@lru_cache(maxsize=64)
def phases(path, modified):
    import numpy as np
    try:
        with np.load(path, allow_pickle=False) as trace:
            times, labels = trace['time'], trace['phase']
            indices = np.r_[0, np.flatnonzero(labels[1:] != labels[:-1])+1] if len(labels) else []
            return [event(str(labels[i]).replace('_',' '),sim=float(times[i])) for i in indices]
    except (ValueError,OSError,KeyError,IndexError):
        return []


def journal_events(path):
    result = []
    if not path.is_file():
        return result
    with path.open() as stream:
        for line in stream:
            try:
                entry = json.loads(line)
            except ValueError:   # A crashed writer may leave a partial last line.
                continue
            msg = entry.get('message') or entry.get('event') or entry.get('action') or entry.get('phase') or entry.get('status')
            if msg:
                result.append(event(str(msg).replace('_',' '),entry.get('wall_time',entry.get('time')),entry.get('sim_seconds')))
    return result


def archived_file(directory, key, name):
    if name not in FILES or BENCH_ID.fullmatch(key):
        return None
    folder = folder_for(key,directory)
    if not folder:
        return None
    path = folder/name
    return path if path.is_file() and not path.is_symlink() else None


def detail(directory, current, db, key):
    if matched:=BENCH_ID.fullmatch(key):
        rows = bench(db, matched[1])
        if not rows:
            return None
        with closing(sqlite3.connect(db.as_uri()+'?mode=ro', uri=True)) as con:
            logs = [event(msg,datetime.fromisoformat(t).timestamp()) for t,msg in
                    con.execute('SELECT timestamp,message FROM events WHERE run_id=? ORDER BY id',(matched[1],))]
        return dict(run=rows[0],events=logs,files=[],views=[])
    folder = folder_for(key,directory)
    if not folder:
        return None
    if WHOLE_ID.fullmatch(key):
        if not (folder.exists() or (directory/(key+'.json')).is_file()):
            return None
        item = whole(directory,key,current)
    else:
        item = onboard(folder,portal.station_status())
        if not item:
            return None
    cameras = views_for(item,folder)
    item['recording_url'] = next(iter(cameras.values()),None)
    files = [dict(label=label,url=f'{BASE}/{key}/file/{name}') for name,label in FILES.items() if archived_file(directory,key,name)]
    logs = journal_events(folder/'lifecycle.jsonl')
    phase_log = journal_events(folder/'controller-events.jsonl')
    if item['station']=='Whole body' and not logs:
        saved = json_file(directory/(key+'.json')) or json_file(folder/'watch-state.json')
        for entry in saved.get('events',[]):
            text = entry.get('event') or entry.get('phase')
            if text:
                logs.append(event(str(text).replace('_',' '),sim=entry.get('t')))
    if item['station']=='Onboard' and not phase_log and (folder/'trajectory.npz').is_file():
        path = folder/'trajectory.npz'
        phase_log = phases(path,path.stat().st_mtime_ns)
    if not logs and not phase_log:
        partial = json_file(folder/'progress.json') or json_file(folder/'watch-state.json')
        if partial.get('phase'):
            logs.append(event(partial['phase'].replace('_',' '),sim=partial.get('sim_seconds',partial.get('seconds'))))
    # Legacy trajectory timestamps use simulation time. Keep those between the start and render events.
    if phase_log and logs:
        idx = next((i for i,v in enumerate(logs) if v['message'] in ('rendering','finished','interrupted')),len(logs))
        logs = logs[:idx]+phase_log+logs[idx:]
    else:
        logs = logs or phase_log
    return dict(run=item,events=logs,files=files,views=[dict(label=k,url=v) for k,v in cameras.items()])
