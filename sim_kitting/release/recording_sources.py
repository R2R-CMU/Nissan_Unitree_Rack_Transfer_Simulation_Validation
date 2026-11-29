"""Discover completed Reel to Real simulation movies without copying their contents."""

import os
import re
import stat
import struct
import subprocess
from pathlib import Path, PurePosixPath

DATA = Path.home() / ".local/share/reel-to-real"
STATE = Path.home() / ".local/state/r2r-kitting"
TMP = Path("/tmp")
MOVIES = {
    ".mp4",
    ".m4v",
    ".mov",
    ".webm",
    ".mkv",
    ".avi",
    ".mpeg",
    ".mpg",
    ".ogv",
    ".mts",
    ".m2ts",
    ".wmv",
}
SKIP = {
    ".git",
    ".venv",
    "venv",
    "site-packages",
    "node_modules",
    "__pycache__",
    "vendor",
    "vendors",
    "third_party",
    "third-party",
    "thirdparty",
    "external",
    "upstream",
    "sources",
    "references",
    "reference",
    "downloads",
    "weights",
    "models",
    "assets",
    "meshes",
    "tests",
    "ffmpeg",
    "build",
    "dist",
    "frames",
    "sensors",
    "robot",
    "r2r-validation-archives",
    "r2r-validation-publication",
    "archive-downloads",
}
MARKERS = (
    "onboard-score.json",
    "trajectory.npz",
    "robot-bus.npz",
    "film-views.json",
    "work-order.json",
    "full-source.log",
)
EXP_GROUP = re.compile(
    r"^(?:r2r-(?:physical-warp(?:\.|$)|d03-clip$|native-upper-render-|d\d{2}-[a-z0-9-]+-study$)|station-[0-9a-f]{32}(?:-|$))"
)
TEMP_PROJECT = re.compile(
    r"^(?:r2r-|onboard-|compact-|batch-|mounted-|source-tray-|nissan-|[a-z][a-z0-9-]+-\d+-head-(?:wrist-)?rgbd?-s\d{2})"
)
PARTIAL = re.compile(
    r"(?:^|[._-])(?:partial|pending|incomplete|inprogress)(?:[._-]|$)|(?:\.part|\.tmp)$",
    re.I,
)
STAGING_DIR = re.compile(
    r"^\.r2r-recording-|^\.(?:recording|film)[._-](?:tmp|partial|pending)", re.I
)
UUID = re.compile(
    r"^(?:station-)?(?:[0-9a-f]{32}|[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12})$", re.I
)
NAMED_VIEWS = (
    "policy-head",
    "policy-wrist",
    "destination",
    "source",
    "robot",
    "follow",
    "wide",
    "head",
    "wrist",
    "eye",
    "grip",
    "operator",
    "overhead",
    "front",
    "side",
    "top",
    "hand",
)
GENERATED_DIRS = {
    "view",
    "views",
    "film",
    "films",
    "recording",
    "recordings",
    "recordings-final",
    "renders",
    "render",
    "media",
    "witness",
    "physical-record",
    "videos",
    "archive",
    "clips",
    "video",
}
ARCHIVE_DIRS = {
    ".operator-runs",
    "operator-runs",
    "onboard",
    "compact-ui",
    "whole-body",
}
IGNORE_TMP = ("r2r-archive-", "r2r-validation-", "r2r-sonic-sim-reference")

D03_CLIPS = {
    "original": "Original shelf",
    "recess": "Shortened guides and thumb recess",
    "confirmed": "Modified shelf with camera confirmation",
    "top-shelf-comparison": "Side by side: original shelf and thumb recess",
    "confirmed-placement": "Side by side: original shelf and confirmed placement",
}
CELL_CAMERA_EXPORT = re.compile(
    r"nissan_(d(?:0[1-9]|1[0-5]))_(wide|robot|destination|source|grip|eye|head|policy-head|policy-wrist)\.mp4",
    re.I,
)
DEMO_CLIPS = {
    "a_pillar_trim": "A-pillar trim",
    "air_duct": "Air duct",
    "sill_trim": "Sill trim",
}
RENDER_CLIPS = {
    "compact1": "Compact render 1",
    "compact-sonic-release": "Compact SONIC release render",
    "full-sonic": "Full SONIC render",
    "optix-instances": "OptiX instances render",
}
DETAIL_VIEWS = {
    "wide-eevee": "Wide view (EEVEE)",
    "hand-proof": "Hand close-up",
    "hand-proof-clear": "Hand close-up (clear view)",
    "hand-proof-insert": "Hand close-up (insertion)",
}


def identify(logical_path):
    """Derive camera and trial independently of the deployment path, for Linux and Mac archives."""
    path = PurePosixPath(str(logical_path).replace("\\", "/"))
    stem = path.stem
    parts = path.parts[:-1]
    lower = stem.lower()
    cell_export = CELL_CAMERA_EXPORT.fullmatch(path.name)
    if cell_export:
        return f"{cell_export[1].upper()} rack transfer export", cell_export[2].lower()
    if (
        path.parent.name in {"receiver-comparison", "r2r-d03-clip"}
        and lower in D03_CLIPS
    ):
        return "D03 upper hatch finisher shelf comparison", D03_CLIPS[lower]
    if parts[-2:] == ("demonstrations", "examples") and lower in DEMO_CLIPS:
        return "Fixed-camera demonstration fixtures", DEMO_CLIPS[lower]
    for i in range(len(parts) - 1, -1, -1):
        if UUID.fullmatch(parts[i]):
            trial = parts[i]
            break
        if (
            parts[i] in ARCHIVE_DIRS
            and i + 1 < len(parts)
            and parts[i + 1] not in GENERATED_DIRS
        ):
            trial = parts[i + 1]
            break
    else:
        trial = None
    camera = next(
        (v for v in NAMED_VIEWS if lower == v or lower.endswith("-" + v)), None
    )
    view_prefix = re.match(
        r"^(?:film-|diagnostic-|camera-|view-)?(wide|head|wrist|eye|robot|grip|source|destination|follow|hand)(?:-|$)",
        lower,
    )
    if camera is None and view_prefix:
        camera = view_prefix.group(1)
    if re.search(r"[-_]head[-_]reinspection$", lower):
        camera = "policy-head" if "policy" in lower else "edited"
    if lower in DETAIL_VIEWS:
        camera = DETAIL_VIEWS[lower]
    elif lower.startswith(("hand-proof", "grip-proof")):
        camera = "grip"
    if path.parent.name in {"blender-review", "compact"} and lower in RENDER_CLIPS:
        camera = RENDER_CLIPS[lower]
    if camera is None:
        camera = (
            "overview"
            if lower in ("film", "preview", "rack-order", "replay")
            or lower.endswith("-replay")
            else "edited"
        )
    if trial is None:
        parent = next((p for p in reversed(parts) if p not in GENERATED_DIRS), None)
        if lower.startswith("rack-order"):
            trial = "rack-order"
        elif (
            parent
            and parent
            not in (
                "sim_kitting",
                "sim-kitting",
                "tmp",
                "data",
                "state",
                "mac",
                "backend",
                "native",
            )
            and (camera != "edited" or path.parent.name != "media")
        ):
            trial = parent
        else:
            trial = stem
    return trial, camera


def _boxes(src, start, end):
    """Yield ISO media atom type and payload bounds without reading media payloads."""
    offset = start
    while offset < end:
        src.seek(offset)
        header = src.read(8)
        if len(header) != 8:
            raise ValueError("truncated atom")
        length, kind = struct.unpack(">I4s", header)
        minimum = 8
        if length == 1:
            wide = src.read(8)
            if len(wide) != 8:
                raise ValueError("truncated extended atom")
            length = struct.unpack(">Q", wide)[0]
            minimum = 16
        elif length == 0:
            length = end - offset
        if length < minimum or offset + length > end:
            raise ValueError("invalid atom size")
        yield kind, offset + minimum, offset + length
        offset += length


def _closed_mp4(src, size):
    """Require a closed index, media and at least one actual video track."""
    mdat = video = False
    try:
        for atom, begin, end in _boxes(src, 0, size):
            if atom == b"mdat" and end > begin:
                mdat = True
            if atom != b"moov":
                continue
            for track, track_begin, track_end in _boxes(src, begin, end):
                if track != b"trak":
                    continue
                for media, media_begin, media_end in _boxes(
                    src, track_begin, track_end
                ):
                    if media != b"mdia":
                        continue
                    for handler, handler_begin, handler_end in _boxes(
                        src, media_begin, media_end
                    ):
                        if handler == b"hdlr" and handler_end - handler_begin >= 12:
                            src.seek(handler_begin + 8)
                            video |= src.read(4) == b"vide"
    except ValueError:
        return False
    return mdat and video


def _open_writers():
    """Skip outputs being encoded, including fragmented containers with an early index."""
    writing = set()
    proc = Path("/proc")
    uid = os.getuid()
    if not proc.is_dir():
        return writing
    for task in proc.iterdir():
        if not task.name.isdecimal():
            continue
        try:
            if task.stat().st_uid != uid:
                continue
            for fd in (task / "fd").iterdir():
                try:
                    target = os.readlink(fd)
                    if Path(target).suffix.lower() not in MOVIES:
                        continue
                    info = (task / "fdinfo" / fd.name).read_text()
                    flags = next(
                        int(line.split()[1], 8)
                        for line in info.splitlines()
                        if line.startswith("flags:")
                    )
                    if flags & os.O_ACCMODE != os.O_RDONLY:
                        st = fd.stat()
                        writing.add((st.st_dev, st.st_ino))
                except (OSError, StopIteration):
                    continue
        except OSError:
            continue
    return writing


def _looks_like_video(path):
    return path.suffix.lower() in MOVIES or (
        path.suffix.lower() in {".part", ".partial", ".pending", ".tmp"}
        and path.with_suffix("").suffix.lower() in MOVIES
    )


def media_issue(path, suffix, stream, size):
    """Validate a recording or an extensionless mirror copy using its source format."""
    if suffix.lower() in (".mp4", ".m4v", ".mov"):
        return None if _closed_mp4(stream, size) else "invalid-or-incomplete-mp4"
    try:
        probe = subprocess.run(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=codec_type",
                "-of",
                "csv=p=0",
                str(path),
            ],
            capture_output=True,
            timeout=15,
        )
    except (OSError, subprocess.TimeoutExpired):
        return "unable-to-probe-container"
    if probe.returncode or b"video" not in probe.stdout.splitlines():
        return "missing-or-invalid-video-track"
    return None


def _issue(path, writing, relative):
    if any(STAGING_DIR.match(p) for p in relative.parts[:-1]) or (
        path.name.startswith(".") and not path.is_symlink()
    ):
        return "temporary-writer-path"
    if path.suffix.lower() not in MOVIES or PARTIAL.search(path.stem):
        return "partial-filename"
    try:
        before = path.lstat()
        if stat.S_ISLNK(before.st_mode):
            return "symbolic-link"
        if not stat.S_ISREG(before.st_mode):
            return "not-regular-file"
        if (before.st_dev, before.st_ino) in writing:
            return "active-writer"
        if before.st_size == 0:
            return "zero-bytes"
        if before.st_size < 16:
            return "truncated-container"
        with path.open("rb") as stream:
            reason = media_issue(path, path.suffix, stream, before.st_size)
            if reason:
                return reason
            after = os.fstat(stream.fileno())
        if (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns) != (
            after.st_dev,
            after.st_ino,
            after.st_size,
            after.st_mtime_ns,
        ):
            return "changed-during-check"
    except FileNotFoundError:
        return "disappeared-during-check"
    except OSError:
        return "unreadable"
    return None


def _walk(root):
    for folder, dirs, files in os.walk(root, followlinks=False):
        base = Path(folder)
        dirs[:] = sorted(
            d
            for d in dirs
            if d.lower() not in SKIP
            and not (base / d).is_symlink()
            and (not d.startswith(".") or d == ".operator-runs" or STAGING_DIR.match(d))
        )
        for f in sorted(files):
            if _looks_like_video(Path(f)):
                yield base / f


def _project_path(path):
    return bool(
        set(path.parts) & ARCHIVE_DIRS
        or "sim_kitting" in path.parts
        or any(k in path.parts for k in ("recordings", "recordings-final"))
    ) or any(
        (p / name).is_file()
        for p in (path.parent, path.parent.parent)
        for name in MARKERS
    )


def _candidates(data, state, temporary):
    for prefix, root in (("data", data), ("state", state)):
        if not root.is_dir() or root.is_symlink():
            continue
        for p in _walk(root):
            yield prefix + "/" + p.relative_to(root).as_posix(), p
    if not temporary.is_dir():
        return
    for root in sorted(temporary.iterdir()):
        try:
            if (
                root.is_symlink()
                or root.stat().st_uid != os.getuid()
                or root.name.startswith(IGNORE_TMP)
            ):
                continue
            if not (TEMP_PROJECT.match(root.name) or root.name == "run"):
                continue
        except FileNotFoundError:
            continue
        if root.is_dir():
            trusted = bool(EXP_GROUP.match(root.name)) or any(
                (root / m).is_file() for m in MARKERS
            )
            for p in _walk(root):
                if root.name == "run" and not trusted:
                    relative = p.relative_to(root)
                    known = "sim_kitting" in relative.parts or any(
                        (ancestor / "robot-bus.npz").is_file()
                        or (ancestor / "onboard-score.json").is_file()
                        or (
                            (ancestor / "trajectory.npz").is_file()
                            and (ancestor / "scene.xml").is_file()
                        )
                        for ancestor in p.parents
                        if ancestor == root or root in ancestor.parents
                    )
                    if not known:
                        continue
                if trusted or _project_path(p):
                    yield "tmp/" + p.relative_to(temporary).as_posix(), p
        elif _looks_like_video(root) and (
            root.with_suffix(".render.json").is_file()
            or root.with_suffix(".json").is_file()
        ):
            yield "tmp/" + root.name, root


def station_sources(data=None, state=None, temporary=None, gaps=None):
    """Yield stable (logical path, file path) pairs for recordings including previous builds.

    When supplied, gaps receives one dict with path, reason, and transient for each omitted
    project recording. Vendor, external and unrelated host media are outside this inventory.
    Distinct builds retain their source identities; callers can deduplicate bytes by SHA-256.
    """
    writing = _open_writers()
    for logical, file in _candidates(
        Path(data or DATA), Path(state or STATE), Path(temporary or TMP)
    ):
        reason = _issue(file, writing, PurePosixPath(logical))
        if reason is None:
            yield logical, file
        elif gaps is not None:
            transient = reason in (
                "active-writer",
                "temporary-writer-path",
                "partial-filename",
                "changed-during-check",
                "disappeared-during-check",
            )
            gaps.append({"path": logical, "reason": reason, "transient": transient})
