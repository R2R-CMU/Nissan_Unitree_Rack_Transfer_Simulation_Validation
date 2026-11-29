"""Mirror team-generated Mac simulation movies to the 5090 by SHA-256."""

import argparse
import fcntl
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

VIDEO = {
    ".mp4",
    ".m4v",
    ".mov",
    ".mkv",
    ".webm",
    ".avi",
    ".mpeg",
    ".mpg",
    ".ogv",
    ".mts",
    ".m2ts",
    ".wmv",
}
EXCLUDE = {
    "vendor",
    "third_party",
    "third-party",
    "reference",
    "references",
    "venv",
    "node_modules",
    "site-packages",
    "build",
    "weights",
    "models",
    "sources",
    "upstream",
}
PROJECT = Path(__file__).resolve().parents[2]
STATE = Path.home() / ".local/state/r2r-kitting"
CACHE = Path.home() / ".cache/reel-to-real/mac-recording-mirror"
REMOTE = "R2R-5090"
STATION_ROOT = Path.home() / ".local/share/r2r-video-mirror"
REMOTE_REL = ".local/share/r2r-video-mirror"
UI_PROOFS = re.compile(
    r"r2r-(?:operator-2h|4ms-[0-9]+|factory-whole-final-ui|compact-operator-[0-9]+|batch-ui-[0-9]+|fast-camera-station)"
)
EXPORT_PROOFS = re.compile(
    r"r2r-(?:walking-ui-(?:media|final[0-9]+)|final-walking-[0-9]+-media|release-default-record-[0-9]+-media|industrial-replay[0-9]+-media|hatch-presentation)"
)
PORTABLE = re.compile(r"r2r-(?:final|portable)\.[A-Za-z0-9]+")
EXPORT_FILM = re.compile(
    r"(?:walking-carry|operator|film-(?:eye|grip|wide|source|destination|robot|head))\.(?:mp4|webm|mov)",
    re.I,
)
NISSAN_EXPORT = re.compile(
    r"(?:nissan|reel[- _]to[- _]real|g1).*?(?:simulat|rack[- _]transfer|whole[- _]rack)"
    r"|(?:simulat|rack[- _]transfer).*?(?:nissan|reel[- _]to[- _]real|g1)",
    re.I,
)


def videos(root):
    if not root.is_dir() or root.is_symlink():
        return
    for here, dirs, names in os.walk(root, followlinks=False):
        here = Path(here)
        dirs[:] = sorted(
            d
            for d in dirs
            if not d.startswith(".")
            and d.lower() not in EXCLUDE
            and not (here / d).is_symlink()
        )
        for name in sorted(names):
            p = here / name
            if name.startswith(".") or p.suffix.lower() not in VIDEO or p.is_symlink():
                continue
            if p.is_file() and p.stat().st_uid == os.getuid():
                yield p


def project_areas(root):
    for sub in (
        "fullstack/results",
        "media",
        "demonstrations/examples",
        "physics/verification",
        "physics/results",
        "locomotion/results",
        "commissioning/results",
        "demonstrations/results",
        "evaluation/results",
    ):
        yield from videos(root / sub)


def discover(project=PROJECT, state=STATE, tmp_roots=None):
    if __package__:
        from .recording_sources import CELL_CAMERA_EXPORT
    else:
        from recording_sources import CELL_CAMERA_EXPORT

    for p in project_areas(project / "sim_kitting"):
        yield "workspace/" + p.relative_to(project).as_posix(), p
    # The on-board UI writes directly to this hidden workspace directory.
    for p in videos(project / ".operator-runs"):
        yield "workspace/" + p.relative_to(project).as_posix(), p
    for area in ("deliverables", "output"):
        for p in videos(project / area):
            if NISSAN_EXPORT.search(p.relative_to(project / area).as_posix()):
                yield "workspace/" + p.relative_to(project).as_posix(), p
    for p in videos(state):
        yield "station-state/" + p.relative_to(state).as_posix(), p
    roots = (
        tmp_roots
        if tmp_roots is not None
        else [Path("/private/tmp"), Path(tempfile.gettempdir())]
    )
    for number, root in enumerate(dict.fromkeys(r.resolve() for r in roots)):
        if not root.is_dir():
            continue
        prefix = "temporary/" if number == 0 else "user-temporary/"
        for p in sorted(root.glob("nissan_*")):
            if (CELL_CAMERA_EXPORT.fullmatch(p.name) and not p.is_symlink()
                    and p.is_file() and p.stat().st_uid == os.getuid()):
                yield prefix + p.name, p
        for p in sorted(root.glob("r2r-*")):
            if p.is_symlink() or not p.is_dir() or p.stat().st_uid != os.getuid():
                continue
            if p.name == "r2r-blender":
                paths = (
                    f for area in ("compact", "batch", "hq") for f in videos(p / area)
                )
            elif UI_PROOFS.fullmatch(p.name):
                paths = videos(p / "whole-body")
            elif EXPORT_PROOFS.fullmatch(p.name):
                paths = (f for f in videos(p) if EXPORT_FILM.fullmatch(f.name))
            elif PORTABLE.fullmatch(p.name):
                paths = project_areas(p / "Reel-to-Real/sim_kitting")
            else:
                continue
            for f in paths:
                yield (
                    prefix + f.relative_to(root).as_posix(),
                    f,
                )


def hash_file(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(2**20), b""):
            h.update(chunk)
    return h.hexdigest()


def capture(cache, roots=None):
    objects = cache / "objects"
    objects.mkdir(parents=True, exist_ok=True)
    rows = []
    for key, p in discover() if roots is None else roots:
        # Copy while hashing so a running recorder cannot mutate the captured blob.
        for attempt in range(3):
            with tempfile.NamedTemporaryFile(dir=cache, delete=False) as scratch:
                temp = Path(scratch.name)
                try:
                    with p.open("rb") as src:
                        before = os.fstat(src.fileno())
                        h = hashlib.sha256()
                        size = 0
                        for chunk in iter(lambda: src.read(2**20), b""):
                            scratch.write(chunk)
                            h.update(chunk)
                            size += len(chunk)
                        after = os.fstat(src.fileno())
                    stable = (before.st_size, before.st_mtime_ns) == (
                        after.st_size,
                        after.st_mtime_ns,
                    ) and size == before.st_size
                    if not stable:
                        continue
                    scratch.flush()
                    sha = h.hexdigest()
                    dest = objects / sha
                    if not dest.exists():
                        temp.replace(dest)
                    elif dest.stat().st_size != size or hash_file(dest) != sha:
                        raise ValueError("Corrupt cached video " + sha)
                    rows.append(
                        dict(path=key, sha256=sha, bytes=size, mtime=before.st_mtime)
                    )
                    break
                finally:
                    temp.unlink(missing_ok=True)
        else:
            raise RuntimeError(
                "Movie is still being written; retained prior manifest: " + key
            )
    return sorted(rows, key=lambda r: r["path"])


def read_manifest(path):
    return [json.loads(s) for s in path.read_text().splitlines() if s]


def encode(rows):
    return "".join(
        json.dumps(r, sort_keys=True, separators=(",", ":")) + "\n" for r in rows
    ).encode()


def station_session(mode):
    root = STATION_ROOT
    root.mkdir(parents=True, exist_ok=True)
    objects = root / "objects"
    objects.mkdir(exist_ok=True)
    incoming = [json.loads(line) for line in sys.stdin if line.strip()]
    sizes = {}
    for r in incoming:
        if (
            not re.fullmatch("[0-9a-f]{64}", r["sha256"])
            or r["bytes"] < 0
            or Path(r["path"]).is_absolute()
            or ".." in Path(r["path"]).parts
            or not r["path"].startswith(
                ("workspace/", "station-state/", "temporary/", "user-temporary/")
            )
        ):
            raise ValueError("Invalid manifest entry")
        sizes[r["sha256"]] = r["bytes"]
    missing = {sha for sha in sizes if not (objects / sha).is_file()}
    if mode == "prepare":
        by_size = defaultdict(set)
        for sha in missing:
            by_size[sizes[sha]].add(sha)
        # Some exact movies already live on the GPU workstation under their run names.
        for base in (Path.home() / ".local/share/reel-to-real", STATE):
            if not missing:
                break
            for p in videos(base):
                if not missing:
                    break
                st = p.stat()
                if st.st_size not in by_size:
                    continue
                sha = hash_file(p)
                if sha not in missing:
                    continue
                with tempfile.NamedTemporaryFile(dir=objects, delete=False) as f:
                    tmp = Path(f.name)
                try:
                    shutil.copyfile(p, tmp)
                    if hash_file(tmp) != sha:
                        continue
                    tmp.replace(objects / sha)
                    missing.remove(sha)
                    by_size[st.st_size].discard(sha)
                    if not by_size[st.st_size]:
                        del by_size[st.st_size]
                finally:
                    tmp.unlink(missing_ok=True)
        print(json.dumps(sorted(missing)))
        return
    if missing:
        raise RuntimeError("Pending movie objects: " + str(len(missing)))
    with (root / "mac-manifest.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        manifest = root / "mac.jsonl"
        current = (
            {r["path"]: r for r in read_manifest(manifest)} if manifest.exists() else {}
        )
        current.update({r["path"]: r for r in incoming})
        verified = set()
        for r in current.values():
            sha = r["sha256"]
            if sha in verified:
                continue
            p = objects / sha
            if p.stat().st_size != r["bytes"] or hash_file(p) != sha:
                raise ValueError("Station movie digest mismatch: " + sha)
            verified.add(sha)
        data = encode(sorted(current.values(), key=lambda r: r["path"]))
        dest = root / "manifests"
        dest.mkdir(exist_ok=True)
        snapshot = dest / (hashlib.sha256(data).hexdigest() + ".jsonl")
        with tempfile.NamedTemporaryFile(dir=root, delete=False) as f:
            f.write(data)
            temp = Path(f.name)
        if not snapshot.exists():
            shutil.copyfile(temp, snapshot)
        temp.replace(manifest)
        print(
            json.dumps(
                dict(
                    paths=len(current),
                    unique_objects=len(verified),
                    unique_bytes=sum((objects / s).stat().st_size for s in verified),
                    manifest_sha256=hashlib.sha256(data).hexdigest(),
                )
            )
        )


def mirror(workers):
    CACHE.mkdir(parents=True, exist_ok=True)
    with (CACHE / "mirror.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        rows = capture(CACHE)
        if not rows:
            raise RuntimeError("No local simulation recordings found")
        data = encode(rows)
        sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        helper = REMOTE_REL + "/helpers/mac-mirror-" + sha + ".py"
        subprocess.run(
            [
                "ssh",
                REMOTE,
                "mkdir -p " + REMOTE_REL + "/helpers " + REMOTE_REL + "/objects",
            ],
            check=True,
        )
        subprocess.run(
            ["scp", "-q", str(Path(__file__).resolve()), REMOTE + ":" + helper],
            check=True,
        )

        def invoke(mode):
            run = subprocess.run(
                ["ssh", REMOTE, "python3 " + helper + " --station " + mode],
                input=data,
                stdout=subprocess.PIPE,
                check=True,
            )
            return json.loads(run.stdout)

        missing = invoke("prepare")
        lengths = {r["sha256"]: r["bytes"] for r in rows}
        print(
            f"{len(rows)} paths, {len(lengths)} distinct movies, {len(missing)} need transfer ({sum(lengths[s] for s in missing)} bytes)",
            flush=True,
        )
        groups = [[] for _ in range(min(workers, len(missing)))]
        totals = [0] * len(groups)
        for s in sorted(missing, key=lengths.__getitem__, reverse=True):
            n = totals.index(min(totals))
            totals[n] += lengths[s]
            groups[n].append(s)

        def transfer(items):
            with tempfile.NamedTemporaryFile(mode="w", dir=CACHE) as f:
                f.write("".join(s + "\n" for s in items))
                f.flush()
                for attempt in range(3):
                    run = subprocess.run(
                        [
                            "rsync",
                            "-a",
                            "--files-from=" + f.name,
                            str(CACHE / "objects") + "/",
                            REMOTE + ":" + REMOTE_REL + "/objects/",
                        ]
                    )
                    if run.returncode == 0:
                        return
                raise RuntimeError("Video transfer failed; rerun to resume")

        with ThreadPoolExecutor(max_workers=workers) as pool:
            list(pool.map(transfer, groups))
        print(json.dumps(invoke("publish"), indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8, choices=range(1, 13))
    p.add_argument("--station", choices=["prepare", "publish"], help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.station:
        station_session(args.station)
    else:
        mirror(args.workers)
