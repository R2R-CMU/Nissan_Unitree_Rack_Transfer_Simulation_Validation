import json
import os
from pathlib import Path
import subprocess
import time

study=Path(__file__).resolve().parent
spec=json.loads((study/'protocol.json').read_text())
base=Path.home()/'.local/share/reel-to-real/onboard-frozen-stock-tags94-ba'
for source, seed in spec['orders']:
    name=f"{spec['cohort']}-{seed}-head-wrist-rgbd-s{source:02d}"
    trial=base/'sim_kitting/fullstack/results/onboard'/name
    while not (trial/'sensor-replay.json').exists():time.sleep(2)
    subprocess.run([str(base/'venv/bin/python'),str(study/'mask_wrist.py'),str(trial),str(study/(name+'-masked.json'))],
                   cwd=base,env={**os.environ,'PYTHONPATH':str(base),'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},check=True)
    print('Mask checked',name,flush=True)
