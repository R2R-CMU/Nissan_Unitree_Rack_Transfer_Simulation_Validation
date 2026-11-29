"""Extract stationary IDs from frozen controller images, without altering the task or its policy."""
import csv
import gzip
import hashlib
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
from sim_kitting.fullstack.onboard_vision import OnboardVision, surveyed_tag_corners

STUDY = Path(__file__).resolve().parent
RUNS = Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"

def scan(job):
    split, order = job
    cv2.setNumThreads(1)
    detector = OnboardVision().tags
    # The optional end-board ID was never physically installed in the stock scene.
    stationary = set(surveyed_tag_corners()) - {214}
    assert len(stationary) == 61
    folder = RUNS/f"stock-pilot-am-{order['seed']}-head-rgbd-s{order['source']:02d}"
    archive = folder/"sensors"
    rows = []
    for exposure in json.loads((archive/"exposures.json").read_text()):
        assert exposure["camera"] == "head"
        img = cv2.imread(str(archive/exposure["rgb"]))
        rgb = cv2.cvtColor(img,cv2.COLOR_BGR2RGB)
        assert hashlib.sha256(rgb.tobytes()).hexdigest() == exposure["rgb_sha256"]
        _, found, _ = detector.detectMarkers(rgb)
        ids = stationary & set(map(int,found.flat)) if found is not None else set()
        rows.append([split,folder.name,exposure["t"]," ".join(map(str, sorted(ids)))])
    return rows

if __name__ == "__main__":
    first=json.loads((STUDY.parent/"protocol.json").read_text())
    second=json.loads((STUDY.parent/"nov29-full-rack/protocol.json").read_text())
    assert first["seed_block"]==62491137 and second["seed_block"]==911290101
    jobs=[(split,order) for split, orders in [("training",first["trials"]),("holdout",second["orders"])] for order in orders]
    assert len(jobs)==30 and len({row["seed"] for _,row in jobs})==30
    temp=STUDY/"frames.csv.gz.pending"
    with ProcessPoolExecutor(max_workers=2) as pool,gzip.open(temp,"wt",newline="") as f:
        writer=csv.writer(f);writer.writerow(["split","run","t","fixed_ids"])
        for rows in pool.map(scan,jobs):writer.writerows(rows)
    os.replace(temp,STUDY/"frames.csv.gz")
