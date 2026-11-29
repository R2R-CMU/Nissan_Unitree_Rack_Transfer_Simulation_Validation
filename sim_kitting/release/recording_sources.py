"""Discover completed Reel to Real simulation movies without copying their contents."""
import os
from pathlib import Path, PurePosixPath
import re
import stat
import struct

DATA = Path.home()/'.local/share/reel-to-real'
STATE = Path.home()/'.local/state/r2r-kitting'
TMP = Path('/tmp')
MOVIES = {'.mp4', '.m4v', '.mov', '.webm', '.mkv', '.avi', '.mpeg', '.mpg', '.ogv', '.mts', '.m2ts', '.wmv'}
SKIP = {'.git', '.venv', 'venv', 'site-packages', 'node_modules', '__pycache__', 'vendor', 'vendors',
        'third_party', 'third-party', 'thirdparty', 'external', 'references', 'reference', 'downloads',
        'weights', 'models', 'assets', 'meshes', 'tests', 'ffmpeg', 'build', 'dist', 'frames', 'sensors',
        'robot', 'r2r-validation-archives', 'r2r-validation-publication', 'archive-downloads'}
MARKERS = ('onboard-score.json','trajectory.npz','robot-bus.npz','film-views.json','work-order.json','full-source.log')
EXP_GROUP = re.compile(r'^(?:r2r-(?:physical-warp(?:\.|$)|d03-clip$|native-upper-render-|d\d{2}-[a-z0-9-]+-study$)|station-[0-9a-f]{32}(?:-|$))')
TEMP_PROJECT = re.compile(r'^(?:r2r-|onboard-|compact-|batch-|mounted-|source-tray-|nissan-|[a-z][a-z0-9-]+-\d+-head-(?:wrist-)?rgbd?-s\d{2})')
PARTIAL = re.compile(r'(?:^|[._-])(?:partial|part|pending|tmp|incomplete|inprogress)(?:[._-]|$)',re.I)
UUID = re.compile(r'^(?:station-)?(?:[0-9a-f]{32}|[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12})$',re.I)
NAMED_VIEWS = ('policy-head','policy-wrist','destination','source','robot','follow','wide','head','wrist','eye','grip','operator','overhead','front','side','top','hand')
GENERATED_DIRS = {'view','views','film','films','recording','recordings','recordings-final','renders','render','media','witness','physical-record','videos','archive','clips','video'}
ARCHIVE_DIRS = {'.operator-runs','operator-runs','onboard','compact-ui','whole-body'}
IGNORE_TMP = ('r2r-archive-', 'r2r-validation-', 'r2r-sonic-sim-reference')

def identify(logical_path):
    """Derive camera and trial independently of the deployment path, for Linux and Mac archives."""
    path=PurePosixPath(str(logical_path).replace('\\','/'))
    stem=path.stem
    parts=path.parts[:-1]
    for i in range(len(parts)-1,-1,-1):
        if UUID.fullmatch(parts[i]):
            trial=parts[i]
            break
        if parts[i] in ARCHIVE_DIRS and i+1<len(parts) and parts[i+1] not in GENERATED_DIRS:
            trial=parts[i+1]
            break
    else:
        trial=None
    lower=stem.lower()
    camera=next((v for v in NAMED_VIEWS if lower==v or lower.endswith('-'+v)),None)
    view_prefix=re.match(r'^(?:film-|diagnostic-|camera-|view-)?(wide|head|wrist|eye|robot|grip|source|destination|follow|hand)(?:-|$)',lower)
    if camera is None and view_prefix:
        camera=view_prefix.group(1)
    if lower.startswith(('hand-proof','grip-proof')):
        camera='grip'
    if camera is None:
        camera='overview' if lower in ('film','preview','rack-order','replay') or lower.endswith('-replay') else 'edited'
    if trial is None:
        parent=next((p for p in reversed(parts) if p not in GENERATED_DIRS),None)
        if lower.startswith('rack-order'):
            trial='rack-order'
        elif parent and parent not in ('sim_kitting','sim-kitting','tmp','data','state','mac') and (camera!='edited' or path.parent.name!='media'):
            trial=parent
        else:
            trial=stem
    return trial,camera

def _closed_mp4(src,size):
    """An interrupted ordinary MP4 may contain valid media but lack its movie index."""
    moov=mdat=False; offset=0
    while offset+8<=size:
        src.seek(offset);header=src.read(8)
        if len(header)!=8:return False
        length,kind=struct.unpack('>I4s',header)
        minimum=8
        if length==1:
            wide=src.read(8)
            if len(wide)!=8:return False
            length=struct.unpack('>Q',wide)[0];minimum=16
        elif length==0:length=size-offset
        if length<minimum or offset+length>size:return False
        moov |= kind==b'moov' and length>minimum
        mdat |= kind==b'mdat' and length>minimum
        offset+=length
    return offset==size and moov and mdat

def _open_writers():
    """Skip outputs being encoded, including fragmented containers with an early index."""
    writing=set(); proc=Path('/proc'); uid=os.getuid()
    if not proc.is_dir():return writing
    for task in proc.iterdir():
        if not task.name.isdecimal():continue
        try:
            if task.stat().st_uid!=uid:continue
            for fd in (task/'fd').iterdir():
                try:
                    target=os.readlink(fd)
                    if Path(target).suffix.lower() not in MOVIES:continue
                    info=(task/'fdinfo'/fd.name).read_text()
                    flags=next(int(l.split()[1],8) for l in info.splitlines() if l.startswith('flags:'))
                    if flags & os.O_ACCMODE != os.O_RDONLY:
                        st=fd.stat()
                        writing.add((st.st_dev,st.st_ino))
                except (OSError,StopIteration):continue
        except OSError:continue
    return writing

def _valid(path,writing):
    if path.suffix.lower() not in MOVIES or path.name.startswith('.') or PARTIAL.search(path.stem):
        return False
    try:
        before=path.lstat()
        if not stat.S_ISREG(before.st_mode) or before.st_size<16 or (before.st_dev,before.st_ino) in writing:return False
        with path.open('rb') as stream:
            if path.suffix.lower() in ('.mp4','.m4v','.mov') and not _closed_mp4(stream,before.st_size):return False
            after=os.fstat(stream.fileno())
        return (before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns)==(after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns)
    except (FileNotFoundError,PermissionError,OSError):return False

def _walk(root):
    for folder,dirs,files in os.walk(root,followlinks=False):
        base=Path(folder)
        dirs[:]=sorted(d for d in dirs if d.lower() not in SKIP and not (base/d).is_symlink() and
                       (not d.startswith('.') or d=='.operator-runs'))
        for f in sorted(files):
            if Path(f).suffix.lower() in MOVIES:yield base/f

def _project_path(path):
    parts=set(path.parts)
    return bool(parts & ARCHIVE_DIRS or 'sim_kitting' in parts or 'recordings' in parts or 'recordings-final' in parts
                or any((p/name).is_file() for p in [path.parent,path.parent.parent] for name in MARKERS))

def station_sources(data=None,state=None,temporary=None):
    """Yield a deterministic logical path and real file per completed recording, including old builds.

    Distinct folders and builds intentionally retain separate identities for matching to source logs.
    Callers can deduplicate physical contents using their computed SHA-256.
    """
    data=Path(data or DATA);state=Path(state or STATE);temporary=Path(temporary or TMP)
    writing=_open_writers()
    for prefix,root in (('data',data),('state',state)):
        if not root.is_dir() or root.is_symlink():continue
        for p in _walk(root):
            if (prefix=='state' or _project_path(p)) and _valid(p,writing):
                yield prefix+'/'+p.relative_to(root).as_posix(),p
    if not temporary.is_dir():return
    for root in sorted(temporary.iterdir()):
        try:
            if root.is_symlink() or root.stat().st_uid!=os.getuid() or root.name.startswith(IGNORE_TMP) or not TEMP_PROJECT.match(root.name):continue
        except FileNotFoundError:continue
        if root.is_dir():
            trusted=bool(EXP_GROUP.match(root.name)) or any((root/m).is_file() for m in MARKERS)
            for p in _walk(root):
                if (trusted or _project_path(p.relative_to(temporary)) or _project_path(p)) and _valid(p,writing):
                    yield 'tmp/'+p.relative_to(temporary).as_posix(),p
        elif _valid(root,writing) and (root.with_suffix('.render.json').is_file() or root.with_suffix('.json').is_file()):
            yield 'tmp/'+root.name,root
