#!/usr/bin/env python3
"""Snapshot and publish the team's 5090 validation evidence without interrupting the station.

Run "sync --workers 4" on R2R-5090 to publish incremental snapshots.
Use "locate MANIFEST PATH" to find a release asset, then
"restore MANIFEST PATH ASSET_DIRECTORY DESTINATION" to verify and unpack one file.
Publication commands check the GitHub account and target repository.
"""
from __future__ import annotations

import argparse
import collections
import concurrent.futures
import contextlib
import datetime as dt
import gzip
import hashlib
import io
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import subprocess
import sys
import tarfile
import tempfile
import time
import zipfile
import zlib

REPOSITORY = "R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation"
URL = f"https://github.com/{REPOSITORY}.git"
ACTOR = "BillyChern"
BRANCH = "codex/validation-logs"
DATA = Path.home()/".local/share/reel-to-real"
CACHE = Path.home()/".local/share/r2r-validation-archives"
CHECKOUT = Path.home()/".local/share/r2r-validation-publication"
STATE = Path.home()/".local/state/r2r-kitting"
CHUNK = 128 * 1024**2
GZIP_LOG_LIMIT = 64 * 1024**2
GZIP_LOG_SUFFIXES = tuple(ext + ".gz" for ext in (
    ".log", ".out", ".err", ".json", ".jsonl", ".ndjson", ".txt", ".csv", ".tsv",
))
TEXT = {".log",".json",".jsonl",".ndjson",".tsv",".csv",".txt",".out",".err",".xml",".yaml",".yml",".toml",".md",".js",".cjs",".html",".css",".sh",".command",".py",".service",".sha256",".patch",".diff",".ffconcat"}
IMAGE = {".png",".jpg",".jpeg",".webp"}
CHECKPOINT_EVIDENCE = IMAGE | {".log", ".out", ".err", ".txt", ".csv", ".tsv", ".ndjson", ".py"}
SIGNALS = {".npy",".npz"}
DB = {".db",".sqlite",".sqlite3"}
SKIP = {"venv",".venv",".git",".cache","__pycache__","node_modules","site-packages","robot","vendor","third_party","third-party","blender","ffmpeg","weights","models",".sonic-models","__MACOSX","dist"}
TEMP_PREFIX = re.compile(
    r"^(?:r2r[-_]|onboard[-_]|station-[a-f0-9]{12,}[-_]"
    r"|[a-z][a-z0-9-]{1,60}-[0-9]{3,10}-head-(?:wrist-)?rgbd?-(?:s[0-9]{2}|shipment)-"
    r"|top-(?:integrated|notch|rails)-d03-[0-9]+(?:\.json)?$"
    r"|(?:derived-hatch-original|hatch-withdraw|source-footing|stock-footing)-.+\.(?:log|json)$)"
)
EXPERIMENT_DIR = re.compile(
    r"history-station|top-view|repeat-latest|release-read|physical-warp"
    r"|^r2r-(?:ab-src|ah-src|top-stance-test|d03-clip|assisted-upper-experiment-v[0-9]+"
    r"|d02-aq[0-9]*-study|native-upper-render-v[0-9]+|pocket-guide-study|stock-supports-[a-z]{2}-evidence)$"
    r"|^top-(?:integrated|notch|rails)-d03-[0-9]+$"
)
EXPERIMENT_MARKERS = {"onboard-score.json","paired-outcomes.json","full-source.log","run-comparison.json","trajectory.npz","robot-bus.npz"}
CODE_DIR = {"fullstack","operator_ui","physics","locomotion","commissioning","evaluation","release","demonstrations"}
SECRET = re.compile(rb"(?i)(?:gh[pousr]_[a-z0-9_]{24,}|github_pat_[a-z0-9_]{30,}|AKIA[0-9A-Z]{16}|(?:sk-(?:proj-|ant-)?)[a-z0-9_\-]{24,}|xox[baprs]-[a-z0-9-]{18,}|AIza[0-9A-Za-z_-]{30,}|-----BEGIN (?:[A-Z0-9]+ )?PRIVATE KEY-----|(?:authorization|proxy-authorization)['\"]?\s*[=:]\s*['\"]?(?:bearer|basic)\s+[a-z0-9._~+/=-]{12,}|https?://[^\s/@:]+:[^\s/@]+@)")
ASSIGN = re.compile(rb"""(?ix)(["']?(?:password|client_secret|access_token|refresh_token|api_key|aws_secret_access_key|private_key|gh_token|github_token)["']?\s*[:=]\s*["'])([^"'\s]{12,})(["'])""")
META = {"filter":"team validation source paths and supported data formats only","time_basis":"UTC","sensor_images":"single stills only","signals":"numeric NPY arrays and screened fixed-width text labels; no pickled or object arrays"}


def run(argv, **kwargs):
    return subprocess.run([str(x) for x in argv], check=True, **kwargs)


def output(argv, **kwargs):
    return run(argv, stdout=subprocess.PIPE, **kwargs).stdout.decode().strip()


def save(path, obj):
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix(path.suffix+".tmp")
    temp.write_text(json.dumps(obj,indent=2,sort_keys=True,allow_nan=False)+"\n")
    temp.replace(path)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def file_hash(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(2**20),b""):h.update(b)
    return h.hexdigest()


def sane_name(text):
    return all(c.isprintable() for c in text) and not any(c in text for c in ("\n","\r","\x00","\\",".."))


def guarded_credentials(content):
    if SECRET.search(content):
        raise ValueError("credential-pattern")
    for match in ASSIGN.finditer(content):
        value=match.group(2)
        if any(s in value for s in (b"$", b"{", b"}", b"<", b">", b"os.",b"getenv",b"REDACT",b"example",b"Placeholder")):continue
        raise ValueError("credential-assignment")


def guarded_text(content):
    guarded_credentials(content)
    if b"data:video/" in content.lower():
        raise ValueError("embedded-video")
    if b"\0" in content:raise ValueError("binary-not-text")


def evidence_suffix(path):
    if path.name.lower().endswith(GZIP_LOG_SUFFIXES):
        return path.with_suffix("").suffix.lower()
    if path.name == "log":
        return ".log"
    return path.suffix.lower()


def screened_gzip_text(content):
    # The archived object keeps its original gzip header, which can include
    # a filename and comment. Screen those bytes as well as the decoded text.
    if not content.startswith(b"\x1f\x8b"):
        raise ValueError("invalid-gzip-log")
    guarded_credentials(content)
    try:
        with gzip.GzipFile(fileobj=io.BytesIO(content)) as stream:
            plain = stream.read(GZIP_LOG_LIMIT + 1)
    except (OSError, EOFError, zlib.error):
        raise ValueError("invalid-gzip-log") from None
    if len(plain) > GZIP_LOG_LIMIT:
        raise ValueError("oversized-gzip-log")
    try:
        plain.decode("utf-8")
    except UnicodeDecodeError:
        raise ValueError("invalid-utf8-gzip-log") from None
    guarded_text(plain)
    return plain


def validate_capture(path, content):
    if path.name.lower().endswith(GZIP_LOG_SUFFIXES):
        screened_gzip_text(content)
    elif path.suffix.lower() in IMAGE | SIGNALS:
        validate_binary(content, path.suffix.lower())
    else:
        guarded_text(content)


def numeric_header(handle):
    import ast, struct
    if handle.read(6)!=b"\x93NUMPY":raise ValueError("not-npy")
    version=handle.read(2)
    length_size=2 if version[:1]==b"\x01" else 4
    length=struct.unpack("<H" if length_size==2 else "<I",handle.read(length_size))[0]
    if length>65536:raise ValueError("nonstandard-array-header")
    meta=ast.literal_eval(handle.read(length).decode("latin-1").strip())
    def safe_dtype(d):
        if isinstance(d,str):return re.fullmatch(r"[|<>=]?[biufc?mM][0-9]*(?:\[[A-Za-z]+\])?",d) is not None
        return isinstance(d,list) and all(isinstance(x,(list,tuple)) and len(x)>=2 and safe_dtype(x[1]) for x in d)
    dtype=meta["descr"]
    if isinstance(dtype,str) and re.fullmatch(r"[|<>=]?[US][0-9]+",dtype):
        # Motor-bus/trajectory files include fixed-width state, part and phase
        # labels alongside numeric columns. Never deserialize Python objects.
        body=handle.read(64*1024*1024+1)
        if len(body)>64*1024*1024:raise ValueError("oversized-label-array")
        codec=("utf-32-be" if dtype.startswith(">") else "utf-32-le") if "U" in dtype else "utf8"
        guarded_text(body.decode(codec).replace("\0","\n").encode())
    elif not safe_dtype(dtype):raise ValueError("non-numeric-array")
    if not isinstance(meta["shape"],tuple) or not all(isinstance(n,int) and n>=0 for n in meta["shape"]):
        raise ValueError("invalid-array-shape")


def validate_binary(data, suffix):
    if suffix==".npy":numeric_header(io.BytesIO(data));return
    if suffix==".npz":
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            for i in z.infolist():
                if not i.filename.endswith(".npy") or not sane_name(i.filename):raise ValueError("non-array-archive-member")
                with z.open(i) as f:numeric_header(f)
        return
    if suffix==".png" and (not data.startswith(b"\x89PNG\r\n\x1a\n") or b"acTL" in data[:128]):raise ValueError("not-single-png")
    if suffix in (".jpg",".jpeg") and not data.startswith(b"\xff\xd8\xff"):raise ValueError("not-jpeg")
    if suffix==".webp" and (data[8:12]!=b"WEBP" or b"ANIM" in data[:256]):raise ValueError("not-still-webp")


def paths_under(root):
    for folder,dirs,files in os.walk(root,followlinks=False):
        here=Path(folder)
        dirs[:]=sorted(d for d in dirs if d not in SKIP and not (here/d).is_symlink())
        for name in sorted(files):
            p=here/name
            if not p.is_symlink() and p.is_file() and sane_name(name):yield p


def category(p,rel,tree=True):
    name=p.name.lower();suffix=evidence_suffix(p)
    if name.startswith("r2r-validation-collector") or name.startswith("r2r-validation-publisher"):return None
    if name.startswith("license") or name.endswith("-license") or name=="notice":return "license"
    if name in {"stop","live.stop","watch-grip","watch-robot","watch-source","watch-eye","watch-destination","watch-wide"}:return "control-marker"
    if name=="onboard_trials.py.orig" and "fullstack" in rel:return "team-source"
    if name in {".station-scorecard-version", ".published-count"} and "results" in rel:return "control-marker"
    if suffix in DB:return "database"
    if suffix not in TEXT|IMAGE|SIGNALS:return None
    if any(k in name for k in ("credential","passwd","password","private-key",".env",".pem")):return None
    if name in {"walk_weights.npz","weights.npz"} or any(k in name for k in ("model_weights","safetensors")):return None
    if "checkpoint" in name and suffix not in CHECKPOINT_EVIDENCE:
        # Restored simulator runs produce ordinary logs, scorer scripts and stills.
        if suffix not in {".json", ".jsonl"} or any(k in name for k in ("model", "weights")):
            return None
    if tree and "sim_kitting" in rel:
        start=rel.index("sim_kitting"); tail=rel[start+1:]
        if "results" in tail:return "measurements"
        if name.endswith(GZIP_LOG_SUFFIXES):return None
        if tail[:2]==("physics","verification") and suffix in {".csv",".jpg",".png",".json"}:return "measurements"
        if tail[:2] in (("fullstack","tags"),("fullstack","cell_labels"),("physics","labels")) and suffix in IMAGE:return "simulation-label"
        if tail and tail[0]=="media":return "evidence" if suffix in IMAGE or suffix==".json" else None
        if tail and tail[0] in CODE_DIR and suffix in {".py",".js",".cjs",".css",".html",".xml",".md",".json",".yml",".yaml",".toml",".txt",".sh"}:return "team-source"
        if len(tail)==1 and suffix in {".py",".txt",".md",".toml",".command"}:return "team-source"
        return None
    if suffix in {".py",".sh",".js",".service"}:return "diagnostic-source"
    if suffix in IMAGE:return "sensor-or-evidence"
    return "measurements"


class Shards:
    def __init__(self,dest):
        self.dest=dest;self.dest.mkdir(parents=True,exist_ok=True)
        self.index=0;self.size=0;self.tar=None;self.assets=[]
    def new(self):
        self.close();self.index+=1;self.size=0
        self.asset=f"objects-{self.index:04d}.tar.zst"
        self.file=(self.dest/self.asset).open("wb")
        self.zstd=subprocess.Popen(["zstd","-q","-3","-T2","-c"],stdin=subprocess.PIPE,stdout=self.file)
        self.tar=tarfile.open(fileobj=self.zstd.stdin,mode="w|",bufsize=2**20)
    def put(self,sha,data):
        if self.tar is None or self.size+len(data)+1024>CHUNK:self.new()
        member="objects/"+sha
        info=tarfile.TarInfo(member);info.size=len(data);info.mtime=0;info.mode=0o644
        self.tar.addfile(info,io.BytesIO(data));self.size+=len(data)+1024
        return self.asset
    def close(self):
        if self.tar is None:return
        self.tar.close();self.zstd.stdin.close();code=self.zstd.wait();self.file.close();self.tar=None
        if code:raise RuntimeError("zstd failed")
        path=self.dest/self.asset
        if path.stat().st_size>=2_000_000_000:raise ValueError("asset exceeds upload limit")
        self.assets.append({"name":path.name,"bytes":path.stat().st_size,"sha256":file_hash(path)})


def sqlite_snapshot(path,work):
    copy=work/"database.sqlite3"
    if copy.exists():copy.unlink()
    src=sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True,timeout=8)
    dst=sqlite3.connect(copy)
    try:
        src.backup(dst,pages=2048,sleep=.02)
        tables={r[0] for r in dst.execute("select name from sqlite_master where type='table'")}
        if not tables or any(re.search(r"(?i)credential|auth_token|passwd|password|user_accounts|cookies",t) for t in tables):
            raise ValueError("non-station-database")
        for line in dst.iterdump():guarded_text(line.encode())
        dst.execute("VACUUM")
    finally:src.close();dst.close()
    return copy.read_bytes()


def has_g1_study_protocol(folder):
    """Recognize a team experiment before its first trial produces a score."""
    path = folder / "protocol.json"
    if path.is_symlink() or not path.is_file():
        return False
    try:
        with path.open("rb") as stream:
            raw = stream.read(65537)
        if len(raw) > 65536:
            return False
        plan = json.loads(raw)
    except (OSError, ValueError):
        return False
    if not isinstance(plan, dict):
        return False
    orders = plan.get("orders")
    if plan.get("profile") in ("head-rgb", "head-rgbd", "head-wrist-rgbd") and isinstance(orders, list) and orders:
        return all(isinstance(order, dict) and "source" in order and "seed" in order for order in orders)
    robot = plan.get("robot")
    seeds = plan.get("seeds")
    return (isinstance(robot, str) and re.search(r"\bG1\b", robot, re.I) is not None
            and isinstance(seeds, list) and bool(seeds) and all(type(seed) is int for seed in seeds))


def candidates():
    for deployment in sorted(DATA.iterdir()):
        if not deployment.is_dir() or deployment.is_symlink():continue
        for p in paths_under(deployment):
            rel=p.relative_to(DATA);kind=category(p,rel.parts)
            if kind: yield p,"deployments/"+rel.as_posix(),kind
    if STATE.is_dir():
        for p in paths_under(STATE):
            kind=category(p,p.relative_to(STATE).parts,False)
            if kind:yield p,"station-state/"+p.relative_to(STATE).as_posix(),kind
    for p in sorted(Path("/tmp").iterdir()):
        if not TEMP_PREFIX.match(p.name) or p.is_symlink():continue
        try:owner=p.stat().st_uid
        except FileNotFoundError:continue
        if owner!=os.getuid():continue
        if p.is_dir() and not EXPERIMENT_DIR.search(p.name):
            if not any((p/name).is_file() for name in EXPERIMENT_MARKERS) and not has_g1_study_protocol(p):continue
        for f in paths_under(p) if p.is_dir() else [p]:
            if not f.is_file():continue
            rel=f.relative_to("/tmp");kind=category(f,rel.parts)
            if kind:yield f,"temporary/"+rel.as_posix(),kind


def project_journal(work,cutoff):
    units=output(["journalctl","--user","--field=_SYSTEMD_USER_UNIT","--no-pager"]).splitlines()
    selected=sorted(u for u in units if u.startswith("r2r-") and u.endswith(".service"))
    meta=work/"units.json";save(meta,selected)
    yield meta,"journal/units.json","service-journal"
    for u in selected:
        dest=work/(u+".log")
        with dest.open("wb") as f:
            run(["journalctl","--user","--no-pager","--no-hostname","--until",cutoff,"-u",u,"-o","short-iso-precise"],stdout=f)
        yield dest,"journal/"+dest.name,"service-journal"


def consistent_read(path):
    for _ in range(3):
        with path.open("rb") as f:
            start=os.fstat(f.fileno());content=f.read(start.st_size);end=os.fstat(f.fileno())
            if start.st_size==len(content) and ((end.st_mtime_ns,end.st_size)==(start.st_mtime_ns,start.st_size)
                or (end.st_size>start.st_size and path.suffix in (".log",".jsonl",".out",".err"))):
                return content,start.st_mtime_ns
        time.sleep(.03)
    raise ValueError("changed-during-capture")


def manifest_rows(root,object_locations=None):
    """Resolve an incremental capture into its exact logical path set."""
    chain=[];source=root
    while True:
        if source.name in {p.name for p in chain}:raise ValueError("Cyclic manifest parent")
        chain.append(source)
        doc=json.loads((source/"snapshot.json").read_text())
        previous=doc.get("parent")
        if not previous:break
        source=source.parent/previous
    rows={}
    for d in reversed(chain):
        drops=d/"removed-paths.json.gz"
        if drops.exists():
            with gzip.open(drops,"rt") as f:
                for n in json.load(f):rows.pop(n,None)
        with gzip.open(d/"paths.jsonl.gz","rt") as f:
            for line in f:
                row=json.loads(line);row.setdefault("release",d.name);rows[row["path"]]=row
                if object_locations is not None:object_locations[row["sha256"]]=(row["release"],row["asset"])
    return rows


def prior_snapshot(object_locations=None):
    published=CHECKOUT/"validation"/"station-5090"
    pointer=published/"latest.json"
    if not pointer.exists():return None,{}
    previous=json.loads(pointer.read_text())["snapshot"]
    return previous,manifest_rows(published/previous,object_locations)


def want_readable(row):
    if row["class"]=="database":return True
    if row["class"] in ("team-source","diagnostic-source","license","sensor-or-evidence"):return False
    path=Path(row["path"]);name=path.name.lower()
    suffix=evidence_suffix(path)
    if suffix in (".log",".out",".err",".jsonl",".ndjson"):return True
    if suffix not in (".json",".txt",".tsv",".csv"):return False
    if "recordings-final" in path.parts or name.endswith((".render.json", ".render.json.gz")):return False
    if name.endswith(GZIP_LOG_SUFFIXES):return True
    if ".operator-runs" in path.parts and path.suffix==".json":return True
    if name in ("progress.json","summary.json","work-order.json","onboard-score.json","events.json","score.json","status.json"):return True
    if any(t in name for t in ("score","result","trials","checkpoint","controller","worker","journal","diagnostic","audit","kpi","incident")):
        return row["bytes"]<=2_000_000
    return row["path"].startswith(("temporary/","journal/")) and row["bytes"]<=2_000_000


def write_readable(base,row,content):
    dest=base/row["path"]
    if dest.name.lower().endswith(GZIP_LOG_SUFFIXES):
        content=screened_gzip_text(content)
        dest=dest.with_name(dest.name+".txt")
    if row["class"]=="database":
        with tempfile.TemporaryDirectory() as d:
            db=Path(d)/"copy.sqlite3";db.write_bytes(content)
            connection=sqlite3.connect(db.resolve().as_uri()+"?mode=ro",uri=True)
            try:
                connection.row_factory=sqlite3.Row
                for (table,) in connection.execute("SELECT name FROM sqlite_master WHERE type='table'"):
                    if not re.fullmatch(r"[A-Za-z0-9_]+",table) or table.startswith("sqlite_"):continue
                    lines=[json.dumps(dict(record),default=lambda x:"[binary database field]",ensure_ascii=False)
                           for record in connection.execute('SELECT * FROM "'+table+'"')]
                    write_readable(base,{"path":row["path"]+"-tables/"+table+".jsonl","class":"database-rows"},
                                   ("\n".join(lines)+("\n" if lines else "")).encode())
            finally:connection.close()
        return
    if len(content)<=2_000_000:
        dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(content)
        return
    dest=Path(str(dest)+".parts");dest.mkdir(parents=True,exist_ok=True)
    start=0;part=1
    while start<len(content):
        end=min(start+1_500_000,len(content))
        if end<len(content):
            split=content.rfind(b"\n",start,end)
            if split>=start:end=split+1
        (dest/f"part-{part:04d}.txt").write_bytes(content[start:end]);start=end;part+=1


def collect(snapshot):
    if shutil.which("zstd") is None:raise RuntimeError("zstd is required to capture a snapshot")
    if not DATA.is_dir():raise RuntimeError("This station has no team deployment root")
    root=CACHE/snapshot
    if (root/"snapshot.json").exists():
        print("Complete snapshot already exists",snapshot);return
    root.mkdir(parents=True,exist_ok=True)
    if (root/"assets").exists():
        raise RuntimeError("Partial capture found; use a fresh snapshot name. Completed uploads can resume independently.")
    start=dt.datetime.now(dt.timezone.utc)
    lookup={}
    previous,old_rows=prior_snapshot(lookup)
    shards=Shards(root/"assets")
    counts=collections.Counter();bytes_by=collections.Counter();matched=set();changed=0;readables=0
    runs=set();trees=set();removed=[];last=time.monotonic()
    man=root/"paths.jsonl.gz"
    with tempfile.TemporaryDirectory(prefix="db-",dir=root) as w, gzip.open(man,"wt",encoding="utf8",compresslevel=4) as out:
        import itertools
        work=Path(w)
        for p,logical,kind in itertools.chain(candidates(),project_journal(work,start.strftime("%Y-%m-%d %H:%M:%S UTC"))):
            try:
                prior=old_rows.get(logical);info=p.stat();content=None
                if (prior and kind not in ("database","service-journal") and prior["bytes"]==info.st_size and
                      prior["mtime_ns"]==info.st_mtime_ns):
                    sha=prior["sha256"];mtime=info.st_mtime_ns;size=prior["bytes"]
                elif kind=="database":content=sqlite_snapshot(p,work);mtime=p.stat().st_mtime_ns
                else:
                    content,mtime=consistent_read(p)
                    validate_capture(p,content)
                if content is not None:sha=digest(content);size=len(content)
                location=lookup.get(sha)
                if location is None:
                    location=(snapshot,shards.put(sha,content));lookup[sha]=location
                row={"path":logical,"class":kind,"bytes":size,"mtime_ns":mtime,"sha256":sha,"release":location[0],"asset":location[1]}
                matched.add(logical)
                if prior is None or prior["sha256"]!=sha:
                    out.write(json.dumps(row,ensure_ascii=True,separators=(",",":"))+"\n");changed+=1
                    if want_readable(row):
                        write_readable(root/"readable",row,content);readables+=1
                counts[kind]+=1;bytes_by[kind]+=size
                pathparts=logical.split("/")
                if pathparts[0]=="deployments":trees.add(pathparts[1])
                for marker in ("onboard",".operator-runs","compact-ui"):
                    if marker in pathparts:
                        i=pathparts.index(marker)
                        if i+2<len(pathparts):runs.add("/".join(pathparts[:i+2]))
                if time.monotonic()-last>15:
                    print(f"Archived {sum(counts.values()):,} paths / {len(lookup):,} unique objects / {shards.index} shards",flush=True);last=time.monotonic()
            except (FileNotFoundError,ValueError,zipfile.BadZipFile,sqlite3.Error) as exc:
                removed.append({"path":logical,"reason":str(exc) if isinstance(exc,ValueError) else type(exc).__name__})
    shards.close()
    deleted=sorted(set(old_rows)-matched)
    with gzip.open(root/"removed-paths.json.gz","wt") as f:json.dump(deleted,f)
    (root/"runs.txt").write_text("\n".join(sorted(runs))+"\n")
    save(root/"exclusions.json",removed)
    save(root/"readable-complete.json",{"paths":readables})
    save(root/"snapshot.json",{"snapshot":snapshot,"started_utc":start.isoformat(),"finished_utc":dt.datetime.now(dt.timezone.utc).isoformat(),
        "source":"R2R-5090","repository":REPOSITORY,"paths":sum(counts.values()),"unique_objects":len(lookup),"deployment_trees":sorted(trees),
        "run_prefixes":len(runs),"classes":dict(counts),"logical_bytes_by_class":dict(bytes_by),"assets":shards.assets,
        "parent":previous,"changed_paths":changed,"removed_paths":len(deleted),"unchanged":bool(previous and not changed and not deleted),
        "manifest_sha256":file_hash(man),"exclusions_count":len(removed),"capture":"One consistent read per file during this window; SQLite online backups. Files created later are covered by later snapshots.","policy":META})
    print("Collected",snapshot,sum(counts.values()),"paths in",len(shards.assets),"shards; excluded",len(removed),flush=True)


def supplement(snapshot):
    """Recover structured text-label arrays from an older restrictive capture."""
    root=CACHE/snapshot
    index=json.loads((root/"snapshot.json").read_text())
    missing=json.loads((root/"exclusions.json").read_text())
    wanted={r["path"] for r in missing if r["reason"]=="non-numeric-array"}
    seen={};known=set()
    with gzip.open(root/"paths.jsonl.gz","rt") as f:
        for line in f:
            item=json.loads(line);seen[item["sha256"]]=item["asset"];known.add(item["path"])
    shards=Shards(root/"assets");shards.index=len(index["assets"])
    recovered=set();extra=[];add={}
    for path,logical,kind in candidates():
        if logical in known or (logical not in wanted and kind not in ("license","control-marker") and not logical.startswith("temporary/")):continue
        try:
            content,mtime=consistent_read(path)
            if kind=="database":continue
            validate_capture(path,content)
        except (FileNotFoundError,ValueError,zipfile.BadZipFile):continue
        sha=digest(content)
        if sha not in seen:seen[sha]=shards.put(sha,content)
        extra.append({"path":logical,"class":kind,"bytes":len(content),"mtime_ns":mtime,"sha256":sha,"asset":seen[sha]})
        recovered.add(logical)
    shards.close()
    if not extra:return
    if (root/"readable-complete.json").exists():(root/"readable-complete.json").unlink()
    with gzip.open(root/"paths.jsonl.gz","at",encoding="utf8",compresslevel=4) as out:
        for row in extra:
            out.write(json.dumps(row,separators=(",",":"))+"\n")
            k=row["class"]
            index["classes"][k]=index["classes"].get(k,0)+1
            index["logical_bytes_by_class"][k]=index["logical_bytes_by_class"].get(k,0)+row["bytes"]
    index["assets"].extend(shards.assets);index["unique_objects"]=len(seen);index["paths"]+=len(extra)
    remaining=[r for r in missing if r["path"] not in recovered]
    index["exclusions_count"]=len(remaining);index["manifest_sha256"]=file_hash(root/"paths.jsonl.gz")
    index["finished_utc"]=dt.datetime.now(dt.timezone.utc).isoformat()
    index["policy"]=META
    save(root/"exclusions.json",remaining);save(root/"snapshot.json",index)
    print("Recovered",len(extra),"label-bearing signals or license files",flush=True)


def render_readable(snapshot):
    root=CACHE/snapshot
    if (root/"readable-complete.json").exists():return
    pending=collections.defaultdict(lambda:collections.defaultdict(list))
    with gzip.open(root/"paths.jsonl.gz","rt") as f:
        for line in f:
            row=json.loads(line)
            if want_readable(row):
                key=(row.get("release",snapshot),row["asset"]);pending[key][row["sha256"]].append(row)
    count=0
    for (release,asset),targets in sorted(pending.items()):
        archive=CACHE/release/"assets"/asset
        reader=subprocess.Popen(["zstd","-dq","-c",archive],stdout=subprocess.PIPE)
        try:
            with tarfile.open(fileobj=reader.stdout,mode="r|",bufsize=2**20) as tar:
                for member in tar:
                    sha=member.name.removeprefix("objects/")
                    if sha not in targets:continue
                    content=tar.extractfile(member).read()
                    if digest(content)!=sha:raise ValueError("Readable evidence checksum mismatch")
                    for row in targets.pop(sha):
                        write_readable(root/"readable",row,content);count+=1
                if targets:raise ValueError(f"Missing readable objects in {asset}")
        finally:
            reader.stdout.close();reader.wait()
    save(root/"readable-complete.json",{"paths":count})
    print("Prepared",count,"browsable logs / metrics / database snapshots",flush=True)


def github_env():
    token=output(["gh","auth","token","--user",ACTOR])
    if not token:raise RuntimeError("Named GitHub account has no available token.")
    env={**os.environ,"GH_TOKEN":token,"GH_PROMPT_DISABLED":"1","GIT_TERMINAL_PROMPT":"0"}
    if output(["gh","api","user","--jq",".login"],env=env)!=ACTOR:
        raise RuntimeError("Wrong authenticated GitHub identity")
    repo=json.loads(output(["gh","api","repos/"+REPOSITORY],env=env))
    if repo["full_name"]!=REPOSITORY or not repo["permissions"].get("push"):
        raise RuntimeError("Wrong remote repository or no push access")
    return env


def git(args,env,quiet=False):
    cmd=["git","-c","credential.helper=","-c","credential.helper=!gh auth git-credential","-C",CHECKOUT,*args]
    if quiet:return output(cmd,env=env,stderr=subprocess.PIPE)
    run(cmd,env=env)


def release_info(tag,env):
    result=output(["gh","api","--paginate",f"repos/{REPOSITORY}/releases?per_page=100","--jq",
                   f'.[]|select(.tag_name=="{tag}")|[.id,.draft]|@tsv'],env=env)
    if not result:return None
    identifier,draft=result.split()
    return int(identifier),draft=="true"


def await_release(tag,env):
    for delay in (0,1,2,4,8,15):
        if delay:time.sleep(delay)
        result=release_info(tag,env)
        if result:return result
    raise RuntimeError("Release creation was accepted but did not become visible")


def assets_for(identifier,env):
    raw=output(["gh","api","--paginate",f"repos/{REPOSITORY}/releases/{identifier}/assets?per_page=100",
                "--jq",".[]|[.name,.size,(.digest // \"-\"),.state,.id]|@tsv"],env=env)
    result={}
    for row in raw.splitlines():
        n,s,d,st,i=row.split("\t");result[n]=(int(s),d,st,int(i))
    return result


def verified(entry,remote,env):
    if remote is None:return False
    size,sha,state,asset_id=remote
    if state!="uploaded":return False
    if size!=entry["bytes"]:raise RuntimeError(f"Remote size mismatch for {entry['name']}; refusing to overwrite.")
    if sha=="-":
        with tempfile.TemporaryFile() as f:
            run(["gh","api","-H","Accept: application/octet-stream",f"repos/{REPOSITORY}/releases/assets/{asset_id}"],env=env,stdout=f)
            f.seek(0);h=hashlib.sha256()
            for b in iter(lambda:f.read(2**20),b""):h.update(b)
            sha="sha256:"+h.hexdigest()
    if sha!="sha256:"+entry["sha256"]:raise RuntimeError(f"Remote checksum mismatch for {entry['name']}; refusing to overwrite.")
    return True


def upload_one(root,tag,entry,env,initial,identifier):
    remote=initial.get(entry["name"])
    if verified(entry,remote,env):return
    path=root/"assets"/entry["name"]
    if file_hash(path)!=entry["sha256"]:raise RuntimeError("Local asset fingerprint changed: "+path.name)
    for attempt in range(6):
        # Clear only an empty GitHub starter record from an interrupted upload
        # while this release is still a draft. Completed assets are immutable.
        if remote and remote[0]==0 and remote[2]=="starter":
            run(["gh","api","--method","DELETE",f"repos/{REPOSITORY}/releases/assets/{remote[3]}"],env=env)
        proc=subprocess.run(["gh","release","upload",tag,str(path),"--repo",REPOSITORY],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
        if proc.returncode==0:return
        remote=assets_for(identifier,env).get(entry["name"])
        if verified(entry,remote,env):return
        print(f"Retry {attempt+1}/6 for {path.name}, gh exit {proc.returncode}",flush=True)
        time.sleep(min(32,2**attempt))
    raise RuntimeError("Repeated upload failure: "+path.name)


def preload(snapshot,workers):
    """Upload sealed shards to a private draft while larger captures finish."""
    env=github_env();root=CACHE/snapshot
    release=release_info(snapshot,env)
    if release is None:
        run(["gh","release","create",snapshot,"--repo",REPOSITORY,"--target","main","--draft",
             "--title","RTX 5090 validation logs · "+snapshot,"--notes","Station capture in progress."],env=env)
        release=await_release(snapshot,env)
    identifier,draft=release
    if not draft:raise RuntimeError("Preloading requires an unpublished draft")
    files=sorted((root/"assets").glob("objects-*.tar.zst"))
    if not (root/"snapshot.json").exists():files=files[:-1]
    initial=assets_for(identifier,env)
    todo=[p for p in files if p.name not in initial or initial[p.name][2]!="uploaded"]
    def upload(path):
        entry={"name":path.name,"bytes":path.stat().st_size,"sha256":file_hash(path)}
        upload_one(root,snapshot,entry,env,initial,identifier)
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        for i,_ in enumerate(pool.map(upload,todo),1):
            if i%5==0:print(f"Preloaded {i}/{len(todo)}",flush=True)


def readme(s):
    tag=s["snapshot"];download=f"https://github.com/{REPOSITORY}/releases/tag/{tag}"
    return f"""# RTX 5090 validation logs

This snapshot contains {s['paths']:,} paths from {len(s['deployment_trees'])} team deployment trees and station diagnostics. The capture covered {s['started_utc']} through {s['finished_utc']}. The list of run prefixes includes individual trials, shipment runs and partial runs.

- [Compressed numerical traces, sensor stills, logs and frozen code]({download})
- [Browse plain per-run controller, worker, service and operator logs and scores](../logs/)
- [New or changed source paths, sizes, object hashes and corresponding release assets](paths.jsonl.gz)
- [Run prefixes](runs.txt)
- [Capture totals and release asset checksums](snapshot.json)
- [Files screened out or unavailable during capture](exclusions.json)

Every unique file is stored under `objects/<SHA-256>` in one compressed tar asset. The first snapshot is a complete manifest. Later manifests list changed paths and refer to their parent snapshot. A row's `release` field identifies the original asset even if it came from an earlier release. Rows without the field use their own snapshot's release. The publisher resolves the manifest chain with `locate PATHS_MANIFEST LOGICAL_PATH`. Download the returned shard under `ASSET_DIRECTORY/RELEASE_NAME/` and run `restore PATHS_MANIFEST LOGICAL_PATH ASSET_DIRECTORY DESTINATION`. Prior versions remain accessible in their original snapshot.

The station was live during capture. Each log is a consistent file read within the capture window. SQLite history was copied through the online backup interface. The service journal covers the user's project-specific systemd units through the start of capture. Video bitstreams, credentials, model weights, software environments and external vendor directories are excluded. Original filenames and source folders identify which measurements were collected together.
"""


def publish(snapshot,workers,stage_only=False):
    if not 1<=workers<=8:raise ValueError("Use 1..8 parallel uploads")
    root=CACHE/snapshot;doc=json.loads((root/"snapshot.json").read_text());env=github_env()
    if doc.get("unchanged"):
        print("No changed files since",doc["parent"],"— no commit, tag or release created.",flush=True);return
    if file_hash(root/"paths.jsonl.gz")!=doc["manifest_sha256"]:raise RuntimeError("Path manifest checksum mismatch")
    if not CHECKOUT.exists():
        run(["git","-c","credential.helper=","-c","credential.helper=!gh auth git-credential","clone","--quiet",URL,CHECKOUT],env=env)
    if git(["remote","get-url","origin"],env,True)!=URL:raise RuntimeError("Publication checkout has a different remote")
    git(["fetch","origin","refs/heads/main:refs/remotes/origin/main"],env)
    branch=git(["branch","--show-current"],env,True)
    if branch!=BRANCH:
        if git(["status","--porcelain"],env,True):raise RuntimeError("Publication checkout has unrelated changes")
        exists=bool(git(["ls-remote","--heads","origin",BRANCH],env,True))
        if exists:git(["fetch","origin",f"refs/heads/{BRANCH}:refs/remotes/origin/{BRANCH}"],env)
        git(["switch","-c",BRANCH,"origin/"+(BRANCH if exists else "main")],env)
    parent=CHECKOUT/"validation"/"station-5090"
    dest=parent/snapshot
    dest.mkdir(parents=True,exist_ok=True)
    for n in ("snapshot.json","runs.txt","paths.jsonl.gz","exclusions.json"):
        shutil.copyfile(root/n,dest/n)
    if (root/"removed-paths.json.gz").exists():shutil.copyfile(root/"removed-paths.json.gz",dest/"removed-paths.json.gz")
    render_readable(snapshot)
    if (root/"readable").exists():shutil.copytree(root/"readable",parent/"logs",dirs_exist_ok=True)
    (parent/"README.md").write_text(
        "# RTX 5090 validation archive\n\n"
        f"[Latest indexed snapshot]({snapshot}/README.md) · [Readable logs and trial scores](logs/)\n\n"
        "The readable tree keeps source folder and run names. Operator histories include exported SQLite tables. "
        "Raw trajectories, motor-bus signals, camera stills, depth arrays, frozen source and database backups "
        "are mapped by SHA-256 to release assets. Each additional snapshot stores only changed paths and new content.\n")
    (dest/"README.md").write_text(readme(doc))
    save(parent/"latest.json",{"snapshot":snapshot,"manifest":snapshot+"/paths.jsonl.gz","release":f"https://github.com/{REPOSITORY}/releases/tag/{snapshot}"})
    source=CHECKOUT/"sim_kitting"/"release"/"sync_station_logs.py";source.parent.mkdir(parents=True,exist_ok=True)
    if Path(__file__).resolve()!=source.resolve():shutil.copyfile(__file__,source)
    git(["add","--",str(parent.relative_to(CHECKOUT)),str(source.relative_to(CHECKOUT))],env)
    user=json.loads(output(["gh","api","user"],env=env))
    commit_env={**env,"GIT_AUTHOR_NAME":ACTOR,"GIT_COMMITTER_NAME":ACTOR,
                "GIT_AUTHOR_EMAIL":f"{user['id']}+{ACTOR}@users.noreply.github.com",
                "GIT_COMMITTER_EMAIL":f"{user['id']}+{ACTOR}@users.noreply.github.com"}
    if git(["diff","--cached","--name-only"],env,True):
        git(["commit","--quiet","-m",f"Archive 5090 station validation logs for {snapshot}"],commit_env)
    git(["push","origin","HEAD:refs/heads/"+BRANCH],env)
    commit=git(["rev-parse","HEAD"],env,True)
    if stage_only:
        print("Published log index on branch",BRANCH,"at",commit,flush=True);return
    release=release_info(snapshot,env)
    if release is None:
        run(["gh","release","create",snapshot,"--repo",REPOSITORY,"--target",commit,"--draft",
             "--title",f"RTX 5090 validation logs · {snapshot}","--notes",f"{doc['paths']:,} source paths, {doc['run_prefixes']:,} run prefixes. File indexes and exact hashes: https://github.com/{REPOSITORY}/tree/{commit}/validation/station-5090/{snapshot}"],env=env)
        release=await_release(snapshot,env)
    if release is None:raise RuntimeError("Could not locate the project release")
    identifier,draft=release;initial=assets_for(identifier,env)
    rows=doc["assets"]
    if not draft and any(r["name"] not in initial for r in rows):raise RuntimeError("Published release is incomplete; refusing to modify it")
    pending=[r for r in rows if r["name"] not in initial or initial[r["name"]][2]!="uploaded"]
    print(f"{len(rows)} assets, {len(pending)} need upload",flush=True)
    if pending:
        with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
            futures=[pool.submit(upload_one,root,snapshot,r,env,initial,identifier) for r in pending]
            for i,future in enumerate(concurrent.futures.as_completed(futures),1):
                future.result()
                if i%5==0 or i==len(pending):print(f"Uploaded {i}/{len(pending)}",flush=True)
    remote=assets_for(identifier,env)
    if set(remote)!={r["name"] for r in rows}:raise RuntimeError("Unexpected or missing assets")
    if not all(verified(r,remote.get(r["name"]),env) for r in rows):raise RuntimeError("Asset verification failed")
    if draft:
        run(["gh","api","--method","PATCH",f"repos/{REPOSITORY}/releases/{identifier}",
             "-f","tag_name="+snapshot,"-f","target_commitish="+commit,"-F","draft=false","-f","make_latest=false",
             "-f",f"body={doc['paths']:,} indexed source paths. Manifest and checksums: https://github.com/{REPOSITORY}/tree/{commit}/validation/station-5090/{snapshot}","--silent"],env=env)
    for delay in (0,1,2,4,8,15):
        if delay:time.sleep(delay)
        if release_info(snapshot,env)==(identifier,False):break
    else:raise RuntimeError("Release publication could not be verified")
    save(root/"published.json",{"snapshot":snapshot,"commit":commit,"release_id":identifier,
                               "manifest_sha256":doc["manifest_sha256"],"verified_assets":len(rows)})
    print("Verified published",snapshot,len(rows),"assets at commit",commit,flush=True)


def sync(workers):
    import fcntl
    CACHE.mkdir(parents=True,exist_ok=True)
    with (CACHE/"sync.lock").open("a+") as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            print("Another publication is active; it owns this interval.");return
        pending=CACHE/"pending.json"
        name=json.loads(pending.read_text())["snapshot"] if pending.exists() else None
        pointer=CHECKOUT/"validation/station-5090"/"latest.json"
        prior=json.loads(pointer.read_text())["snapshot"] if pointer.exists() else None
        if prior and prior!=name and not (CACHE/prior/"published.json").exists():
            env=github_env();info=release_info(prior,env)
            prior_doc=json.loads((CHECKOUT/"validation/station-5090"/prior/"snapshot.json").read_text())
            if info is None or info[1]:raise RuntimeError("Previous snapshot is still publishing; retry this interval after its public release.")
            previous_assets=assets_for(info[0],env)
            if not all(verified(a,previous_assets.get(a["name"]),env) for a in prior_doc["assets"]):
                raise RuntimeError("Previous release assets could not be verified.")
            save(CACHE/prior/"published.json",{"snapshot":prior,"release_id":info[0],"manifest_sha256":prior_doc["manifest_sha256"],"verified_assets":len(prior_doc["assets"])})
        if not name or not (CACHE/name/"snapshot.json").exists():
            name="station-5090-"+dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ").lower()
            save(pending,{"snapshot":name});collect(name)
        publish(name,workers)
        pending.unlink()


def restore(manifest,logical,assets,dest):
    row=manifest_rows(manifest.parent)[logical]
    path=assets/row["release"]/row["asset"]
    if not path.exists():path=assets/row["release"]/"assets"/row["asset"]
    if not path.exists() and row["release"]==manifest.parent.name:path=assets/row["asset"]
    reader=subprocess.Popen(["zstd","-dq","-c",path],stdout=subprocess.PIPE)
    try:
        with tarfile.open(fileobj=reader.stdout,mode="r|") as tar:
            for member in tar:
                if member.name=="objects/"+row["sha256"]:
                    content=tar.extractfile(member).read()
                    if digest(content)!=row["sha256"]:raise ValueError("Restored object checksum mismatch")
                    with dest.open("xb") as f:f.write(content)
                    return
        raise ValueError("Object missing from archive")
    finally:
        reader.stdout.close();reader.wait()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="action",required=True)
    for a in ("collect","supplement","preload","publish","stage","readable"):
        s=sub.add_parser(a);s.add_argument("snapshot")
        if a in ("preload","publish","stage"):s.add_argument("--workers",type=int,default=4)
    s=sub.add_parser("sync");s.add_argument("--workers",type=int,default=4)
    s=sub.add_parser("locate");s.add_argument("manifest",type=Path);s.add_argument("logical")
    s=sub.add_parser("restore");s.add_argument("manifest",type=Path);s.add_argument("logical");s.add_argument("asset_directory",type=Path);s.add_argument("destination",type=Path)
    args=parser.parse_args()
    if args.action=="sync":return sync(args.workers)
    if args.action=="locate":
        row=manifest_rows(args.manifest.parent)[args.logical]
        print(json.dumps({**row,"download_url":f"https://github.com/{REPOSITORY}/releases/download/{row['release']}/{row['asset']}"},indent=2));return
    if args.action=="restore":return restore(args.manifest,args.logical,args.asset_directory,args.destination)
    if not re.fullmatch(r"station-5090-[a-z0-9][a-z0-9.-]{1,75}",args.snapshot):parser.error("Use an immutable station-5090-... snapshot name")
    if args.action=="collect":collect(args.snapshot)
    elif args.action=="supplement":supplement(args.snapshot)
    elif args.action=="preload":preload(args.snapshot,args.workers)
    elif args.action=="readable":render_readable(args.snapshot)
    elif args.action=="stage":publish(args.snapshot,args.workers,stage_only=True)
    else:publish(args.snapshot,args.workers)


if __name__=="__main__":main()
