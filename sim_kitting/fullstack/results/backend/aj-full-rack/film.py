"""Publish all views of this single predeclared order, retaining the sensor movie."""
import fcntl
import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import Request, urlopen
from sim_kitting.fullstack.onboard_movies import current, verify
from sim_kitting.fullstack.onboard_portal import film, read, render, write

run_id = "hatch-withdraw-aj-901009688-head-rgbd-shipment"
folder = Path("sim_kitting/fullstack/results/onboard").resolve() / run_id
while not (folder / "onboard-score.json").is_file():
    time.sleep(3)
score = read(folder / "onboard-score.json")
with (folder / ".onboard-film.lock").open("a+") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    manifest, directory = film(folder)
    if not current(manifest, score):
        render(folder, str(Path.home() / ".local/share/r2r-blender-4.5/bin/python"), True)
    receipt = verify(folder)
    manifest, directory = film(folder)

def probe(view):
    url = f"http://100.122.29.80:8770/api/whole-body/video/onboard-{run_id}/{view}"
    req = Request(url, headers={"Range": "bytes=0-1"})
    with urlopen(req, timeout=8) as response:
        media_type = response.headers.get_content_type()
        assert response.status == 206 and media_type == "video/mp4", (view, response.status, media_type)
        assert len(response.read(2)) == 2
        return {"url": url, "status": response.status, "type": media_type,
                "range": response.getheader("Content-Range")}

views = list(manifest["views"]) + ["policy-head"]
assert len(views) == 8 and "grip" in views
for attempt in range(12):
    try:
        with ThreadPoolExecutor(max_workers=4) as workers:
            confirmed = dict(zip(views, workers.map(probe, views)))
        break
    except OSError:
        if attempt == 11:
            raise
        time.sleep(5)
write(folder / "published-films.json", {"views": confirmed, "verified": receipt,
       "head_sensor_film": read(folder / "policy-head.json")})
print(json.dumps({"seconds": score["sim_seconds"], "frames": receipt["frames"],
                  "routes": sorted(confirmed)}), flush=True)
