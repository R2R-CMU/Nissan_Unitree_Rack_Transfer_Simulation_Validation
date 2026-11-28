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


def trials(root):
    for path in sorted(root.glob('r2r-*')):
        if path.is_symlink() or path.stat().st_uid!=os.getuid() or PRIVATE.search(path.name):
            continue
        if path.is_file():
            if path.suffix.lower() in TYPES:
                yield path
            continue
        for folder, dirs, names in os.walk(path):
            here=Path(folder)
            dirs[:]=[n for n in dirs if n not in SKIP and not n.startswith('.') and not (here/n).is_symlink()]
            if set(names) & MARKERS:
                yield from archive.paths_under(here)
                dirs.clear()
            elif len(here.relative_to(path).parts)>=3:
                dirs.clear()


def local_database(path, work):
    try:
        return archive.sqlite_snapshot(path,work)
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
        return archive.sqlite_snapshot(source,work)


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
                suffix=p.suffix.lower()
                if p.is_symlink() or p.stat().st_uid!=os.getuid() or any(PRIVATE.search(n) for n in rel.parts):
                    continue
                if suffix not in TYPES and not (suffix in archive.IMAGE and 'sensors' in rel.parts) and not (
                        suffix=='.sqlite3' and prefix=='station' and p.name=='history.sqlite3') and p.name!='scene.xml':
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
                            data=local_database(p,Path(work))
                        else:
                            data,stamp=archive.consistent_read(p)
                            identity=[len(data),stamp]
                            if suffix in archive.SIGNALS|archive.IMAGE:archive.validate_binary(data,suffix)
                            else:archive.guarded_text(data)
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
