"""Build the browsable GitHub catalog alongside the complete recording inventory."""

import json
import re
from collections import defaultdict
from datetime import datetime, timezone
from hashlib import sha256
from html import escape
from pathlib import Path
from urllib.parse import quote

REPOSITORY = "R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation"
CAMERAS = {
    "wide": "Both racks",
    "robot": "Follow G1",
    "source": "Source rack",
    "destination": "Destination rack",
    "grip": "Right-hand close-up",
    "policy-head": "G1 head · controller input",
    "policy-wrist": "Right wrist · controller input",
    "head": "G1 head · replay",
    "eye": "Docking view · replay",
    "overview": "Overview",
    "follow": "Follow camera",
    "hand": "Hand view",
    "wrist": "Wrist view",
    "operator": "Operator view",
    "overhead": "Overhead",
    "front": "Front view",
    "side": "Side view",
    "top": "Top view",
    "edited": "Edited recording",
}
PAGE_SIZE = 100


def label(value):
    """Escape captured names as literal text inside GitHub Markdown tables and links."""
    text = escape(str(value), quote=False).replace("|", "&#124;")
    return re.sub(r"([\\\[\]`*_])", r"\\\1", text).replace("\n", " ").replace("\r", " ")


def timestamp(value):
    return datetime.fromtimestamp(float(value), tz=timezone.utc).strftime(
        "%Y-%m-%d %H:%M:%S"
    )


def trial_key(host, trial):
    digest = sha256(json.dumps([host, trial], ensure_ascii=False).encode()).hexdigest()[
        :16
    ]
    slug = re.sub(r"[^a-z0-9]+", "-", trial.lower()).strip("-")[:60].rstrip("-")
    return f"{slug or 'trial'}-{digest}"


def download(row):
    tag = quote(row["tag"], safe="")
    asset = quote(row["asset"], safe="")
    return f"https://github.com/{REPOSITORY}/releases/download/{tag}/{asset}"


def page_name(key, index):
    return f"{key}{'-p' + str(index + 1) if index else ''}.md"


def navigation(key, index, count):
    links = []
    if index:
        links.append(f"[Previous page]({page_name(key, index - 1)})")
    if index + 1 < count:
        links.append(f"[Next page]({page_name(key, index + 1)})")
    if count > 1:
        links.append(f"Page {index + 1} of {count}")
    return " · ".join(links)


def trial_table(trials, prefix):
    lines = [
        "| Last file update (UTC) | Trial | Host | Views | Files |",
        "|---|---|---|---:|---:|",
    ]
    for trial in trials:
        title = label(trial["name"]) or "Unnamed trial"
        link = f"[{title}]({prefix}{trial['key']}.md)"
        lines.append(
            f"| {trial['date']} | {link} | {label(trial['host'])} | {trial['views']} | {trial['files']} |"
        )
    return lines


def save(path, text):
    content = text.encode()
    if path.is_file() and path.read_bytes() == content:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    from tempfile import NamedTemporaryFile

    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        stream.write(content)
        temporary = Path(stream.name)
    temporary.replace(path)


def write_index(folder: Path, rows: list):
    """Render rows from all hosts into one UTC catalog. The caller publishes the Git checkout."""
    folder = Path(folder)
    grouped = defaultdict(list)
    for row in rows:
        grouped[(str(row["host"]), str(row["trial"]))].append(row)
    browse = folder / "browse"
    inventory = browse / "generated-pages.json"
    previous = set(json.loads(inventory.read_text())) if inventory.is_file() else set()
    generated = set()

    def page(relative, lines):
        save(browse / relative, "\n".join(lines).rstrip() + "\n")
        generated.add(relative)

    camera_order = {name: index for index, name in enumerate(CAMERAS)}
    months = defaultdict(list)
    all_trials = []
    for (host, trial), files in sorted(grouped.items()):
        files = sorted(
            files,
            key=lambda r: (
                camera_order.get(r["camera"], len(CAMERAS)),
                str(r["camera"]).casefold(),
                -float(r["mtime"]),
                str(r["path"]),
                str(r["sha256"]),
                str(r["tag"]),
                str(r["member"]),
            ),
        )
        key = trial_key(host, trial)
        date = timestamp(max(float(r["mtime"]) for r in files))
        month = date[:7]
        trial_row = dict(
            name=trial,
            host=host,
            key=key,
            date=date,
            views=len({r["camera"] for r in files}),
            files=len(files),
        )
        months[month].append(trial_row)
        all_trials.append(trial_row)
        details = [
            dict(
                host=host,
                trial=trial,
                camera=r["camera"],
                mtime=r["mtime"],
                utc=timestamp(r["mtime"]),
                path=r["path"],
                bytes=r["bytes"],
                sha256=r["sha256"],
                tag=r["tag"],
                asset=r["asset"],
                member=r["member"],
                download_url=download(r),
            )
            for r in files
        ]
        page(
            f"trials/{key}.json",
            [json.dumps(details, ensure_ascii=False, indent=2, allow_nan=False)],
        )
        # Multiple deployment folders can contain precisely the same movie.
        # Keep all source paths in JSON, with one download per camera and digest.
        unique = {}
        for r in files:
            unique.setdefault((r["camera"], r["sha256"]), r)
        movies = list(unique.values())
        count = (len(movies) + PAGE_SIZE - 1) // PAGE_SIZE
        for index in range(count):
            lines = [
                f"# {label(trial) or 'Unnamed trial'}",
                "",
                f"[Catalog](../../README.md) · [{month}](../months/{month}.md) · [Exact paths and checksums]({key}.json)",
                "",
                f"Host **{label(host)}** · Last file update **{date} UTC**",
                "",
                "Choose a camera, download its ZIP and open the listed member.",
                "",
                "| Camera | File updated (UTC) | File size | Download | Member inside ZIP |",
                "|---|---|---:|---|---|",
            ]
            for r in movies[index * PAGE_SIZE : (index + 1) * PAGE_SIZE]:
                camera = (
                    label(CAMERAS.get(r["camera"], r["camera"])) or "Unspecified camera"
                )
                member = (
                    escape(str(r["member"]), quote=False)
                    .replace("|", "&#124;")
                    .replace("\n", "&#10;")
                    .replace("\r", "&#13;")
                )
                size = f"{int(r['bytes']):,} B"
                action = (
                    "Download reassembly instructions"
                    if r["member"] == "README.txt"
                    else "Download ZIP"
                )
                lines.append(
                    f"| {camera} | {timestamp(r['mtime'])} | {size} | [{action}]({download(r)}) | <code>{member}</code> |"
                )
            lines.extend(["", navigation(key, index, count)])
            page("trials/" + page_name(key, index), lines)

    for month, trials in months.items():
        trials.sort(key=lambda t: (t["date"], t["key"]), reverse=True)
        count = (len(trials) + PAGE_SIZE - 1) // PAGE_SIZE
        for index in range(count):
            lines = [
                f"# Recordings for {month}",
                "",
                "[All recordings](../../README.md)",
                "",
                *trial_table(
                    trials[index * PAGE_SIZE : (index + 1) * PAGE_SIZE], "../trials/"
                ),
                "",
                navigation(month, index, count),
            ]
            page("months/" + page_name(month, index), lines)

    all_trials.sort(key=lambda t: (t["date"], t["key"]), reverse=True)
    intro = [
        "# Trial recordings",
        "",
        "Open a trial, choose a camera and download the ZIP that contains that view. "
        "Times are the original files’ last modification times in UTC.",
        "",
        f"**{len(all_trials):,} trials · {len(rows):,} recording files** · [Download the full catalog (CSV, gzip)](catalog.csv.gz)",
    ]
    if all_trials:
        intro.extend(
            [
                "",
                "## Recent recordings",
                "",
                *trial_table(all_trials[:12], "browse/trials/"),
                "",
                "## Browse by month",
                "",
                "| Month (UTC) | Trials | Files |",
                "|---|---:|---:|",
            ]
        )
        for month, trials in sorted(months.items(), reverse=True):
            intro.append(
                f"| [{month}](browse/months/{month}.md) | {len(trials):,} | {sum(t['files'] for t in trials):,} |"
            )
    else:
        intro.extend(["", "The catalog is waiting for its first recording."])
    save(folder / "README.md", "\n".join(intro) + "\n")

    # A trial's last file can move it to another month. Remove only pages named
    # in our previous inventory, within the two generated subdirectories.
    for old in previous - generated:
        if re.fullmatch(r"(?:months|trials)/[a-z0-9-]+\.(?:md|json)", old):
            (browse / old).unlink(missing_ok=True)
    save(inventory, json.dumps(sorted(generated), indent=2) + "\n")
