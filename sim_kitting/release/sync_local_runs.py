"""Collect the Mac simulator's native trials and station logs alongside the GPU evidence."""
import fcntl
import json
import os
from contextlib import closing
from pathlib import Path
import re
import sqlite3
import subprocess
import tempfile

from . import sync_station_logs as archive

DEST = '.local/share/reel-to-real/mac-local-evidence/sim_kitting/fullstack/results/mac'
CACHE = Path.home()/'.cache/reel-to-real/local-validation'
TYPES = {'.log','.txt','.out','.err','.json','.jsonl','.ndjson','.csv','.tsv','.npz','.npy'}
MARKERS = archive.EXPERIMENT_MARKERS | {'scene.xml','summary-trials.jsonl','fixture-contacts.jsonl'}
SKIP = archive.SKIP | {'meshes','build','frames','sources','target','opt','lib','bin','site','Chrome','Default'}
PRIVATE = re.compile(r'(?i)(pdf|slides?|notion|gmail|oauth|credential|password|presentation|cookies|keychain|\.env|sources\.grafana)')
LEGACY_TRIAL = re.compile(
    r'r2r-(?:aj-sheet|s04-est|blender|full-suite-a|hatch-cohort-evidence|'
    r'native-(?:door|release)-panel|onboard-(?:check|first-optics|patches)|'
    r'physical-nose-grid|physics-variants|industrial-tuned011-media|'
    r'profile-modality-final270-media|release-ui|ui-results-final|'
    r'(?:door-freeze|flat-label-e)\.[A-Za-z0-9]+)'
)
LEGACY_BATCH_PREFIXES = ('compact-', 'batch-', 'mounted-', 'source-tray-', 'nissan-')
LEGACY_DIAGNOSTICS = {
    'stock-native-clearance.json', 'mounted-visible-single-timing.log',
    'compact-sense.log', 'compact-flange.log', 'compact-mount-survey.log', 'compact-cams.log'
}
SENSOR_REPORT = re.compile(
    r'(?:[a-z][a-z0-9-]+-[0-9]+-head-(?:wrist-)?rgbd?-(?:s[0-9]{2}|shipment)|'
    r'station-[a-f0-9]{32})-(?:hatch-flow-(?:sensors|judge)|top-camera-diagnostic|'
    r'top-remount-[0-9_.-]+)\.json'
)
LEGACY_SUMMARIES = re.compile(r'r2r-(?:freeze-[0-9]+|qualification-final|full-suite-a)')
LEGACY_UI = re.compile(
    r'r2r-(?:ui-kit-evidence(?:-final)?|release-ui|ui-results-final|'
    r'industrial-tuned[0-9]+-media|profile-modality-final[0-9]+-media)'
)
UI_SCREENSHOTS = {'operator-running.png','manager-complete.png'}
PROJECT_IMPORT = re.compile(rb'(?:\bfrom\s+|\bimport\s+|-m\s+)sim_kitting\.(?:fullstack|physics|locomotion|operator_ui)\b')


def legacy_summary(path):
    return path.name == 'log' and bool(LEGACY_SUMMARIES.fullmatch(path.parent.name))


def legacy_screenshot(path):
    return path.name in UI_SCREENSHOTS and bool(LEGACY_UI.fullmatch(path.parent.name))


def simulator_script(path):
    if not path.name.startswith('r2r-') or path.suffix not in {'.py','.sh'}:
        return False
    with path.open('rb') as stream:
        source=stream.read(1024*1024+1)
    return len(source)<=1024*1024 and bool(PROJECT_IMPORT.search(source))


def legacy_batch(folder):
    return all((folder/name).is_file() for name in ('scene.xml','trajectory.npz','summary.json'))


def legacy_input(path):
    if path.name in LEGACY_DIAGNOSTICS or SENSOR_REPORT.fullmatch(path.name):
        return path.is_file()
    if not path.name.startswith(LEGACY_BATCH_PREFIXES):
        return False
    if path.is_dir():
        return legacy_batch(path)
    if path.suffix != '.log' or not path.is_file():
        return False
    if legacy_batch(path.with_suffix('')):
        return True
    # Some early experiment scripts formatted decimal parameters differently in
    # their log and folder names. The first robot phase identifies these runs.
    with path.open('rb') as stream:
        return bool(re.search(rb'^\s*[0-9.]+\s+1/[0-9]+\s+part_[0-9]+\s+walk_to_source\b', stream.read(200)))


def trials(root):
    if not root.is_dir():
        return
    for path in sorted(root.iterdir()):
        if path.is_symlink() or PRIVATE.search(path.name):
            continue
        try:
            if path.stat().st_uid != os.getuid() or not (path.name.startswith('r2r-') or legacy_input(path)):
                continue
        except FileNotFoundError:
            continue
        if path.is_file():
            if archive.evidence_suffix(path) in TYPES or simulator_script(path):
                yield path
            continue
        for folder, dirs, names in os.walk(path):
            here=Path(folder)
            dirs[:]=[n for n in dirs if n not in SKIP and not n.startswith('.') and not (here/n).is_symlink()]
            if set(names) & MARKERS or ('protocol.json' in names and archive.has_g1_study_protocol(here)):
                yield from archive.paths_under(here)
                dirs.clear()
                continue
            # Older comparison scripts wrote their metrics directly into the
            # experiment folder, often alongside separate per-trial folders.
            if here == path and (LEGACY_TRIAL.fullmatch(path.name) or LEGACY_SUMMARIES.fullmatch(path.name)
                                 or LEGACY_UI.fullmatch(path.name)):
                for name in sorted(names):
                    candidate = here/name
                    if (archive.sane_name(name) and candidate.is_file() and not candidate.is_symlink()
                            and (LEGACY_TRIAL.fullmatch(path.name) or legacy_summary(candidate)
                                 or legacy_screenshot(candidate) or name=='history.sqlite3')):
                        yield candidate
            elif here == path and 'history.sqlite3' in names:
                yield here/'history.sqlite3'
            if len(here.relative_to(path).parts)>=3:
                dirs.clear()


def local_database(path, work, operator_history=False):
    try:
        data=archive.sqlite_snapshot(path,work)
    except sqlite3.OperationalError:
        # macOS may deny creation of a shared-memory file for a closed WAL
        # database opened read-only. Only copy a stable, checkpointed main file.
        sidecars=[Path(str(path)+suffix) for suffix in ('-wal','-journal','-shm')]
        if any(f.exists() for f in sidecars):
            raise
        data,stamp=archive.consistent_read(path)
        if path.stat().st_mtime_ns!=stamp or any(f.exists() for f in sidecars):
            raise
        source=work/'station-copy.sqlite3'
        source.write_bytes(data)
        with closing(sqlite3.connect(source)) as staged:
            staged.execute("pragma journal_mode=delete").fetchone()
        data=archive.sqlite_snapshot(source,work)
    if operator_history:
        # Old operator stations predate the parts catalog. Their run and event
        # schemas identify the simulator and can be checked on the WAL-inclusive copy.
        required={'runs': {'id','started','ended','part','job','status','seconds','snapshot'},
                  'events': {'id','timestamp','run_id','kind','message'}}
        with closing(sqlite3.connect((work/'database.sqlite3').as_uri()+'?mode=ro',uri=True)) as copied:
            for table,columns in required.items():
                actual={row[1] for row in copied.execute(f'pragma table_info({table})')}
                if not columns <= actual:
                    raise ValueError('unrecognized operator history schema')
    return data


def collect():
    folder=CACHE/'inputs'
    folder.mkdir(parents=True,exist_ok=True)
    receipt=CACHE/'files.json'
    previous=json.loads(receipt.read_text()) if receipt.is_file() else {}
    captured=dict(previous)
    streams=[('station',archive.STATE,archive.paths_under(archive.STATE))]
    for i,root in enumerate(dict.fromkeys([Path('/private/tmp').resolve(),Path(tempfile.gettempdir()).resolve()])):
        streams.append(('temporary' if i==0 else 'user-temporary',root,trials(root)))
    counts={'files':0,'changed':0,'bytes':0}
    skipped=[]
    with tempfile.TemporaryDirectory(dir=CACHE) as work:
        for prefix,root,entries in streams:
            for p in entries:
                rel=p.relative_to(root)
                suffix=archive.evidence_suffix(p)
                if p.is_symlink() or p.stat().st_uid!=os.getuid() or any(PRIVATE.search(n) for n in rel.parts):
                    continue
                if suffix not in TYPES and not (suffix in archive.IMAGE and ('sensors' in rel.parts or legacy_screenshot(p))) and not (
                        prefix!='station' and len(rel.parts)==1 and simulator_script(p)) and p.name not in (
                        'history.sqlite3','scene.xml','receiver_checkpoint.py'):
                    continue
                if not archive.category(p,rel.parts,False):
                    continue
                key=str(Path(prefix)/rel)
                try:
                    st=p.stat()
                    identity=[st.st_size,st.st_mtime_ns]
                    dest=folder/key
                    if (identity!=previous.get(key) or not dest.exists() or suffix=='.sqlite3'):
                        if suffix=='.sqlite3':
                            data=local_database(p,Path(work),operator_history=p.name=='history.sqlite3')
                        else:
                            data,stamp=archive.consistent_read(p)
                            identity=[len(data),stamp]
                            archive.validate_capture(p,data)
                        dest.parent.mkdir(parents=True,exist_ok=True)
                        if not dest.exists() or archive.file_hash(dest)!=archive.digest(data):
                            tmp=dest.with_name(dest.name+'.pending')
                            tmp.write_bytes(data);tmp.replace(dest)
                            os.utime(dest,ns=(identity[1],identity[1]))
                            counts['changed']+=1
                        captured[key]=identity
                    counts['files']+=1;counts['bytes']+=dest.stat().st_size
                except (FileNotFoundError,ValueError,sqlite3.Error) as e:
                    skipped.append({'path':key,'reason':type(e).__name__ if isinstance(e,sqlite3.Error) else str(e) if isinstance(e,ValueError) else 'missing during capture'})
    (folder/'capture-gaps.json').write_text(json.dumps(skipped,indent=2)+'\n')
    tmp=receipt.with_suffix('.pending');tmp.write_text(json.dumps(captured));tmp.replace(receipt)
    subprocess.run(['ssh','-o','BatchMode=yes','R2R-5090','mkdir -p '+DEST],check=True)
    subprocess.run(['rsync','-a',str(folder)+'/', 'R2R-5090:'+DEST+'/'],check=True)
    print(f"{counts['files']} local evidence files ({counts['bytes']} bytes), {counts['changed']} changed, {len(skipped)} capture gaps. Mirrored to the 5090.")


if __name__=='__main__':
    CACHE.mkdir(parents=True,exist_ok=True)
    with (CACHE/'capture.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        collect()
