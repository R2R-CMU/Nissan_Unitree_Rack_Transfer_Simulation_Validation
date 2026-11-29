"""Render only the four work orders, sharing one Blender scene between them."""
from pathlib import Path
import fcntl
import json
import sys
import time
from sim_kitting.fullstack.onboard_movies import verify, verified
from sim_kitting.fullstack.onboard_portal import render, read

plan=json.loads((Path(__file__).resolve().parent/'protocol.json').read_text())
archive=Path('sim_kitting/fullstack/results/onboard').resolve()
cache={}
for order in plan['orders']:
    folder=archive/f"stock-pilot-am-{order['seed']}-head-rgbd-s{order['source']:02d}"
    while not (folder/'onboard-score.json').is_file():
        time.sleep(2)
    score=read(folder/'onboard-score.json')
    with (folder/'.onboard-film.lock').open('a+') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not verified(folder,score):
            render(folder,sys.executable,True,cache)
        verify(folder)
    print('Complete',folder.name,flush=True)
