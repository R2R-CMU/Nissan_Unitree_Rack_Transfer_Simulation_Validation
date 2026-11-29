"""Add verified continuous-order results to the station's existing tag comparison."""
import argparse
import fcntl
from html import escape
import json
import os
from pathlib import Path
import re
import tempfile
from urllib.parse import urlencode

study = Path(__file__).resolve().parent
section_id = "shipment-comparison"
block = re.compile(r'<!-- rack order evidence -->.*?<!-- end rack order evidence -->', re.S)
anchor = '<div class="tag-order-tools">'

def panel():
    pairs = json.loads((study / "results.json").read_text())["pairs"]
    rows = []
    for draw, pair in enumerate(pairs, 1):
        assert [r["tags"] for r in pair] == [94, 49]
        for row in pair:
            attempted = row["attempted"]
            assert len(row["rows"]) == 15 and len(row["videos"]) == 8
            url = "/history?" + urlencode({"run":row["run"], "camera":"wide"})
            rows.append(f'<tr><th scope="row"><a href="{escape(url)}">Start {draw} · {row["tags"]} tags</a></th>'
                        f'<td>{row["placed"]} of {attempted}</td><td>{row["drops"]}</td>'
                        f'<td>{row["interventions"]}</td><td>{row["time_s"]:.1f} s</td></tr>')
    finished = sum(row["placed"] == 15 for pair in pairs for row in pair)
    return (f'<details id="{section_id}"><summary>Continuous 15-part orders</summary>'
            f'<p>{finished} of {len(rows)} full orders finished unaided. Each run started with 15 parts. '
            'The robot and parts stayed where the last transfer left them. Select a start to play the recording.</p>'
            '<table class="tag-metrics" aria-label="Continuous rack order results"><thead><tr>'
            '<th scope="col">Recording</th><th scope="col">Placed / tried</th><th scope="col">Drops</th>'
            '<th scope="col">Help</th><th scope="col">Elapsed</th></tr></thead><tbody>'
            + ''.join(rows) + '</tbody></table></details>')

def channels():
    data = json.loads((study.parent / "nov29-head-rgb-49/results.json").read_text())
    assert data["fully_verified_pairs"] == len(data["pairs"]) == 4
    counts = {}
    for key in ("rgb","rgbd"):
        arms = [p[key] for p in data["pairs"]]
        counts[key] = tuple(sum(bool(v[k]) for v in arms) for k in ("success","drop","help"))
    rows = []
    for pair in data["pairs"]:
        cells = []
        for key in ("rgb","rgbd"):
            arm = pair[key]
            url = "/history?" + urlencode({"run":arm["run"], "camera":"policy-head"})
            outcome = "Placed" if arm["success"] else "Dropped" if arm["drop"] else "Needed help"
            cells.append(f'<td><a href="{escape(url)}">{outcome} · {arm["elapsed_s"]:.1f} s</a></td>')
        rows.append(f'<tr><th scope="row">S{pair["source"]:02d} → D{pair["destination"]:02d}<small>Start {pair["seed"]}</small></th>'
                    + ''.join(cells)+'</tr>')
    stats = []
    for key, name in (("rgb","Color"),("rgbd","Color + depth")):
        success, drop, help_count = counts[key]
        stats.append(f"{name}: {success}/4 placed, {drop}/4 dropped, {help_count}/4 needed help.")
    return ('<details id="channel-comparison"><summary>Head camera with and without depth</summary>'
            '<p>Four single-part orders used the same head camera, encoders, IMU and 49 fixed tags. '
            + " ".join(stats) + ' Choose a result to see the original head-camera recording.</p>'
            '<table class="tag-orders" aria-label="Color and depth results"><thead><tr><th scope="col">Order</th>'
            '<th scope="col">Color only</th><th scope="col">Color + depth</th></tr></thead><tbody>'
            + ''.join(rows) + '</tbody></table></details>')

def publish(page):
    directory = os.open(page.parent, os.O_RDONLY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        old = page.read_text()
        snippet = '<!-- rack order evidence -->' + channels() + panel() + '<!-- end rack order evidence -->'
        if block.search(old):
            assert len(block.findall(old)) == 1
            new = block.sub(lambda _:snippet, old)
        else:
            assert old.count(anchor) == 1
            new = old.replace(anchor, snippet + '\n    ' + anchor)
        if new == old:
            return
        with tempfile.NamedTemporaryFile(mode="w", delete=False, dir=page.parent) as f:
            f.write(new)
            name = Path(f.name)
        try:
            name.chmod(page.stat().st_mode & 0o777)
            name.replace(page)
        finally:
            name.unlink(missing_ok=True)
    finally:
        os.close(directory)

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("page", type=Path)
    publish(parser.parse_args().page)
