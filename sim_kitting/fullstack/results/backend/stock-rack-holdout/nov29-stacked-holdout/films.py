"""Render and verify the seven replay views for every scored run of a protocol (one lane, station orders first)."""
import fcntl, json, os, subprocess, sys, time
from pathlib import Path
study = Path(sys.argv[1]).resolve(); plan = json.loads((study/'protocol.json').read_text())
deploy = Path.home()/'.local/share/reel-to-real'; live = deploy/'latency-g7xzu7oS'
runs = live/'sim_kitting/fullstack/results/onboard'
view = study.parent/'nov29-all-cell-tag-comparison/view.py'
lease = Path.home()/'.cache/reel-to-real/onboard-gpu'/os.environ.get('R2R_LEASE', '2')
log = (study/'films.jsonl').open('a')
order = [(arm, c) for c in plan['cases'] for arm in plan['arms']]
for arm, c in order:
    tag = 'shipment' if c.get('source') is None else 's%02d' % c['source']
    folder = runs/f"{plan['arms'][arm]}-{c['seed']}-{plan['profile']}-{tag}"
    receipt = study/'views'/(folder.name+'-views.json'); receipt.parent.mkdir(exist_ok=True)
    if receipt.exists() or not (folder/'onboard-score.json').exists(): continue
    while True:
        with lease.open('a') as lock:
            try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError: pass
            else:
                if json.loads((runs/'.station.json').read_text()).get('status') not in {'running', 'queued', 'rendering'}:
                    begin = time.time()
                    code = subprocess.run([str(live/'venv/bin/python'), '-u', str(view), str(folder), str(receipt)], cwd=live,
                                          env={**os.environ, 'PYTHONPATH': str(live), 'MUJOCO_GL': 'egl'}, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
                    log.write(json.dumps(dict(run=folder.name, returncode=code.returncode, wall_s=round(time.time()-begin, 1), error=code.stderr[-300:] if code.returncode else None))+'\n'); log.flush()
                    break
        time.sleep(2)
