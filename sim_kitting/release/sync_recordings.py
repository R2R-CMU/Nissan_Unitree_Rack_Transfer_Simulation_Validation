"""Archive original simulation movies on GitHub and index each trial and view.

Run this module on the Mac to mirror its recordings and publish both hosts.
On the 5090 the same command collects station files and all previously mirrored Mac films. A previous interrupted upload resumes before a new scan.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import contextlib
import csv
import datetime as dt
import fcntl
import gzip
import hashlib
import io
import json
import re
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path

try:
    from . import sync_station_logs as gh
    from .recording_index import write_index
    from .recording_sources import identify, media_issue, station_sources
    from .recording_volumes import SPLIT_ABOVE_BYTES, archive_large_movie
except ImportError:
    import sync_station_logs as gh
    from recording_index import write_index
    from recording_sources import identify, media_issue, station_sources
    from recording_volumes import SPLIT_ABOVE_BYTES, archive_large_movie

CACHE = Path.home() / ".local/share/r2r-recording-archives"
CHECKOUT = Path.home() / ".local/share/r2r-recording-publication"
MIRROR = Path.home() / ".local/share/r2r-video-mirror"
BRANCH = "codex/recordings"
CATALOG = Path("validation/recordings")
FIELDS = (
    "host",
    "path",
    "trial",
    "camera",
    "mtime",
    "sha256",
    "bytes",
    "tag",
    "asset",
    "member",
)
BUNDLE_LIMIT = 160 * 1024**2
MAX_NEW_BYTES = 48 * 1024**3


def git(args, env):
    return gh.output(
        [
            "git",
            "-c",
            "credential.helper=",
            "-c",
            "credential.helper=!gh auth git-credential",
            "-C",
            CHECKOUT,
            *args,
        ],
        env=env,
    )


def prepare_checkout(env):
    if not CHECKOUT.exists():
        CHECKOUT.mkdir(parents=True)
        git(["init", "-q", "-b", BRANCH], env)
        git(["remote", "add", "origin", gh.URL], env)
    if (
        git(["remote", "get-url", "origin"], env) != gh.URL
        or git(["branch", "--show-current"], env) != BRANCH
    ):
        raise RuntimeError("Unexpected recording publication checkout")
    status = git(["status", "--porcelain"], env)
    if status and not (
        (CACHE / "pending.json").exists() or (CACHE / "refresh.json").exists()
    ):
        raise RuntimeError("Unexpected edits in recording publication checkout")
    if git(["ls-remote", "--heads", "origin", BRANCH], env):
        git(
            [
                "fetch",
                "-q",
                "origin",
                f"refs/heads/{BRANCH}:refs/remotes/origin/{BRANCH}",
            ],
            env,
        )
        if not subprocess.run(
            ["git", "-C", CHECKOUT, "rev-parse", "--verify", "HEAD"],
            capture_output=True,
        ).returncode:
            git(["merge", "--ff-only", "origin/" + BRANCH], env)
        else:
            git(["checkout", "-B", BRANCH, "origin/" + BRANCH], env)


def save_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        name = Path(temp.name)
    try:
        with (
            name.open("wb") as raw,
            gzip.GzipFile(fileobj=raw, filename="", mode="wb", mtime=0) as gz,
        ):
            with io.TextIOWrapper(gz, encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=FIELDS)
                writer.writeheader()
                writer.writerows(rows)
        name.replace(path)
    finally:
        name.unlink(missing_ok=True)


def read_rows(path):
    if not path.is_file():
        return []
    with gzip.open(path, "rt", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        row["bytes"] = int(row["bytes"])
        row["mtime"] = float(row["mtime"])
    return rows


def candidates(discovery_gaps):
    for logical, path in station_sources(gaps=discovery_gaps):
        yield "5090", logical, path, None, None
    # Historical manifests retain earlier versions when a movie was re-encoded at the same path.
    seen = set()
    manifests = sorted((MIRROR / "manifests").glob("*.jsonl"))
    if (MIRROR / "mac.jsonl").is_file():
        manifests.append(MIRROR / "mac.jsonl")
    for manifest in manifests:
        with manifest.open() as stream:
            for line in stream:
                row = json.loads(line)
                sha = row["sha256"]
                if not re.fullmatch("[0-9a-f]{64}", sha):
                    raise ValueError("Invalid mirror fingerprint")
                key = (row["path"], sha)
                if key in seen:
                    continue
                seen.add(key)
                yield (
                    "Mac",
                    row["path"],
                    MIRROR / "objects" / sha,
                    sha,
                    float(row["mtime"]),
                )


def signature(path):
    s = path.stat()
    return (s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns)


def collect(root, tag, prior):
    old = {(r["host"], r["path"], r["sha256"]) for r in prior}
    locations = {
        r["sha256"]: {k: r[k] for k in ("tag", "asset", "member")} for r in prior
    }
    additions = []
    deferred = []
    files = {}
    read_bytes = 0
    index_path = CACHE / "source-hashes.json"
    hash_cache = json.loads(index_path.read_text()) if index_path.is_file() else {}
    discovery_gaps = []
    for host, logical, path, expected, mtime in candidates(discovery_gaps):
        try:
            before = signature(path)
            # Mirroring an old Mac movie can create a fresh station file. The
            # original modification time describes when its recorder last wrote.
            source_mtime_ns = before[3] if mtime is None else int(mtime * 1e9)
            if time.time_ns() - source_mtime_ns < 10_000_000_000:
                deferred.append([host, logical, "recently written"])
                continue
            key = host + "/" + logical
            cached = hash_cache.get(key)
            if cached and cached[:-1] == list(before):
                sha = cached[-1]
            else:
                if host == "Mac":
                    with path.open("rb") as stream:
                        reason = media_issue(
                            path, Path(logical).suffix, stream, before[2]
                        )
                    if reason:
                        deferred.append([host, logical, reason])
                        continue
                sha = gh.file_hash(path)
                if signature(path) != before:
                    deferred.append([host, logical, "changed during capture"])
                    continue
                hash_cache[key] = [*before, sha]
            if expected and expected != sha:
                raise RuntimeError("Mirror content mismatch: " + logical)
            version = (host, logical, sha)
            if version in old:
                continue
            if sha not in locations and sha not in files:
                if files and read_bytes + before[2] > MAX_NEW_BYTES:
                    deferred.append([host, logical, "next release volume"])
                    continue
                files[sha] = (path, logical, before)
                read_bytes += before[2]
            trial, camera = identify(logical)
            additions.append(
                dict(
                    host=host,
                    path=logical,
                    trial=trial,
                    camera=camera,
                    mtime=mtime if mtime is not None else before[3] / 1e9,
                    sha256=sha,
                    bytes=before[2],
                )
            )
            old.add(version)
        except FileNotFoundError:
            deferred.append([host, logical, "source disappeared during capture"])
    deferred.extend(["5090", gap["path"], gap["reason"]] for gap in discovery_gaps)
    gh.save(index_path, hash_cache)
    deferred.sort()
    gh.save(CACHE / "deferred.json", deferred)
    print(
        f"Discovery: {len(additions)} new file versions, {len(files)} new videos, {read_bytes:,} bytes, {len(deferred)} deferred",
        flush=True,
    )
    if not additions:
        return False
    assets = root / "assets"
    assets.mkdir(parents=True)
    entries = []
    with contextlib.ExitStack() as stack:
        archive = None
        current_bytes = 0
        for sha, (path, logical, before) in files.items():
            if before[2] > SPLIT_ABOVE_BYTES:
                stack.close()
                archive = None
                base = f"https://github.com/{gh.REPOSITORY}/releases/download/{tag}"
                chunks, kit = archive_large_movie(
                    path, logical, sha, assets, download_base=base
                )
                entries.extend(chunks)
                locations[sha] = dict(tag=tag, **kit)
                continue
            if archive is None or current_bytes + before[2] > BUNDLE_LIMIT:
                stack.close()
                bundle = assets / f"recordings-{len(entries) + 1:04d}.zip"
                entries.append(bundle)
                archive = stack.enter_context(
                    zipfile.ZipFile(bundle, "x", compression=zipfile.ZIP_STORED)
                )
                current_bytes = 0
            # Include the digest in the member name for unambiguous extraction.
            basename = re.sub(r"[^\w.() -]", "_", Path(logical).name)[:125]
            member = f"{sha[:16]}/{basename}"
            fingerprint = hashlib.sha256()
            with (
                path.open("rb") as src,
                archive.open(member, "w", force_zip64=True) as dst,
            ):
                for data in iter(lambda: src.read(1024**2), b""):
                    fingerprint.update(data)
                    dst.write(data)
            if fingerprint.hexdigest() != sha:
                raise RuntimeError("Source changed before ZIP capture: " + logical)
            current_bytes += before[2]
            locations[sha] = dict(tag=tag, asset=bundle.name, member=member)
    for row in additions:
        row.update(locations[row["sha256"]])
    save_rows(root / "additions.csv.gz", additions)
    # Keep a recoverable manifest inside the release as well as in Git.
    shutil.copyfile(root / "additions.csv.gz", assets / "recording-index.csv.gz")
    entries.append(assets / "recording-index.csv.gz")
    metadata = [
        dict(name=p.name, bytes=p.stat().st_size, sha256=gh.file_hash(p))
        for p in entries
    ]
    gh.save(root / "deferred.json", deferred)
    gh.save(
        root / "snapshot.json",
        dict(
            tag=tag,
            assets=metadata,
            new_paths=len(additions),
            new_objects=len(files),
            video_bytes=read_bytes,
            deferred=len(deferred),
        ),
    )
    return True


def upload(root, doc, env, workers):
    tag = doc["tag"]
    rel = gh.release_info(tag, env)
    if rel is None:
        gh.run(
            [
                "gh",
                "release",
                "create",
                tag,
                "--repo",
                gh.REPOSITORY,
                "--target",
                "main",
                "--draft",
                "--title",
                "Rack-transfer simulation recordings · "
                + tag.removeprefix("recordings-"),
                "--notes",
                f"{doc['new_paths']:,} recorded paths. [Find a trial and camera](https://github.com/{gh.REPOSITORY}/tree/{BRANCH}/{CATALOG}).",
            ],
            env=env,
        )
        rel = gh.await_release(tag, env)
    identifier, draft = rel
    initial = gh.assets_for(identifier, env)
    missing = [
        a for a in doc["assets"] if not gh.verified(a, initial.get(a["name"]), env)
    ]
    if missing and not draft:
        raise RuntimeError("Published recording assets changed")
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        jobs = [
            pool.submit(gh.upload_one, root, tag, a, env, initial, identifier)
            for a in missing
        ]
        for i, job in enumerate(concurrent.futures.as_completed(jobs), 1):
            job.result()
            if i % 5 == 0 or i == len(jobs):
                print(f"Uploaded {i}/{len(jobs)} assets", flush=True)
    remote = gh.assets_for(identifier, env)
    if set(remote) != {a["name"] for a in doc["assets"]} or not all(
        gh.verified(a, remote.get(a["name"]), env) for a in doc["assets"]
    ):
        raise RuntimeError("Remote release contents failed verification")
    if draft:
        gh.run(
            [
                "gh",
                "api",
                "--method",
                "PATCH",
                f"repos/{gh.REPOSITORY}/releases/{identifier}",
                "-F",
                "draft=false",
                "-f",
                "make_latest=false",
                "--silent",
            ],
            env=env,
        )
    for delay in (0, 1, 2, 4, 8, 15):
        time.sleep(delay)
        if gh.release_info(tag, env) == (identifier, False):
            return
    raise RuntimeError("Recording release is still private")


def publish_index(root, doc, env):
    dest = CHECKOUT / CATALOG
    rows = read_rows(dest / "catalog.csv.gz")
    keys = {(r["host"], r["path"], r["sha256"]) for r in rows}
    rows.extend(
        r
        for r in read_rows(root / "additions.csv.gz")
        if (r["host"], r["path"], r["sha256"]) not in keys
    )
    rows.sort(key=lambda r: (r["host"], r["path"], r["mtime"], r["sha256"]))
    for row in rows:
        row["trial"], row["camera"] = identify(row["path"])
    save_rows(dest / "catalog.csv.gz", rows)
    write_index(dest, rows)
    deferred = root / "deferred.json"
    if not deferred.is_file():
        deferred = CACHE / "deferred.json"  # First archive format
    shutil.copyfile(deferred, dest / "deferred.json")
    if doc["deferred"]:
        (dest / "snapshots").mkdir(exist_ok=True)
        shutil.copyfile(deferred, dest / "snapshots" / (doc["tag"] + "-deferred.json"))
    gh.save(dest / "snapshots" / (doc["tag"] + ".json"), doc)
    commit_index(
        env,
        rows,
        f"Index {doc['new_paths']:,} simulation recording paths for {doc['tag']}",
    )


def commit_index(env, rows, message):
    git(["add", "--", str(CATALOG)], env)
    if git(["diff", "--cached", "--name-only"], env):
        user = json.loads(gh.output(["gh", "api", "user"], env=env))
        email = f"{user['id']}+{gh.ACTOR}@users.noreply.github.com"
        commit_env = {
            **env,
            "GIT_AUTHOR_NAME": gh.ACTOR,
            "GIT_COMMITTER_NAME": gh.ACTOR,
            "GIT_AUTHOR_EMAIL": email,
            "GIT_COMMITTER_EMAIL": email,
        }
        git(["commit", "-q", "-m", message], commit_env)
    git(["push", "-q", "origin", "HEAD:refs/heads/" + BRANCH], env)
    head = git(["rev-parse", "HEAD"], env)
    if git(["ls-remote", "origin", "refs/heads/" + BRANCH], env).split()[0] != head:
        raise RuntimeError("GitHub recording index changed during verification")
    author = gh.output(
        ["gh", "api", f"repos/{gh.REPOSITORY}/commits/{head}", "--jq", ".author.login"],
        env=env,
    )
    if author != gh.ACTOR:
        raise RuntimeError("Unexpected GitHub author")
    print(
        f"Verified {len(rows):,} file versions, {len({r['sha256'] for r in rows}):,} unique movies. GitHub catalog {head}.",
        flush=True,
    )


def refresh_unchanged(prior, env):
    """Publish changed discovery gaps or labels even when every movie is already archived."""
    if not prior:
        return
    dest = CHECKOUT / CATALOG
    marker = CACHE / "refresh.json"
    gaps = CACHE / "deferred.json"
    stored = dest / "deferred.json"
    gap_changed = not stored.is_file() or gaps.read_bytes() != stored.read_bytes()
    labels_changed = False
    for row in prior:
        labels = identify(row["path"])
        if labels != (row["trial"], row["camera"]):
            row["trial"], row["camera"] = labels
            labels_changed = True
    if not (gap_changed or labels_changed or marker.exists()):
        return
    gh.save(marker, {"refresh": True})
    save_rows(dest / "catalog.csv.gz", prior)
    write_index(dest, prior)
    shutil.copyfile(gaps, stored)
    commit_index(env, prior, "Refresh recording labels and outstanding capture gaps")
    marker.unlink()


def sync(workers):
    CACHE.mkdir(parents=True, exist_ok=True)
    with (CACHE / "sync.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("Recording publication already running", flush=True)
            return
        env = gh.github_env()
        prepare_checkout(env)
        pending = CACHE / "pending.json"
        if pending.is_file():
            tag = json.loads(pending.read_text())["tag"]
        else:
            tag = (
                "recordings-"
                + dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ").lower()
            )
            with tempfile.TemporaryDirectory(dir=CACHE) as tmp:
                stage = Path(tmp) / tag
                prior = read_rows(CHECKOUT / CATALOG / "catalog.csv.gz")
                if not collect(stage, tag, prior):
                    refresh_unchanged(prior, env)
                    return
                stage.rename(CACHE / tag)
            gh.save(pending, {"tag": tag})
        root = CACHE / tag
        doc = json.loads((root / "snapshot.json").read_text())
        upload(root, doc, env, workers)
        publish_index(root, doc, env)
        gh.save(root / "published.json", {"tag": tag, "verified": True})
        pending.unlink()
        (CACHE / "refresh.json").unlink(missing_ok=True)
        # Once the release and index are verified, the redundant staging ZIPs can go.
        shutil.rmtree(root / "assets")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, choices=range(1, 9), default=4)
    workers = parser.parse_args().workers
    if sys.platform == "darwin":
        helpers = Path(__file__).resolve().parent
        gh.run(
            [
                sys.executable,
                helpers / "mirror_recordings.py",
                "--workers",
                str(workers),
            ]
        )
        target = ".local/share/r2r-recording-tools"
        gh.run(["ssh", "-o", "BatchMode=yes", "R2R-5090", "mkdir -p " + target])
        filenames = (
            "sync_recordings.py",
            "sync_station_logs.py",
            "recording_sources.py",
            "recording_index.py",
            "recording_volumes.py",
        )
        gh.run(
            [
                "rsync",
                "-a",
                *[helpers / n for n in filenames],
                "R2R-5090:" + target + "/",
            ]
        )
        gh.run(
            [
                "ssh",
                "-o",
                "BatchMode=yes",
                "R2R-5090",
                f"cd {target} && nice -n 12 ionice -c2 -n7 python3 -u sync_recordings.py --workers {workers}",
            ]
        )
    else:
        sync(workers)
