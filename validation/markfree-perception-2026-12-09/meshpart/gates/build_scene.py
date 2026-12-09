"""G1 helper: write the OnboardJob scene XML for one stock order as run() builds it.
Usage: PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=<fork> <fork>/venv/bin/python build_scene.py <fork> <out.xml> <seed> [--mesh]
Run from the fork root. --mesh sets mesh_part_override to the pillar copy (option on)."""
import sys
from pathlib import Path
fork, out, seed = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3])
import os
os.chdir(fork)
sys.path.insert(0, str(fork))
from sim_kitting.fullstack.onboard_trials import policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.compact_cell import SEQUENCE, TARGETS
options = policy_options()
if '--mesh' in sys.argv:
    options['mesh_part_override'] = {'lh_upper_b_pillar': 'mesh_parts/lh_upper_b_pillar_copy'}
seq = list(zip(SEQUENCE, TARGETS))
job = OnboardJob(orders=seq, sensor_profile='head-wrist-rgbd', seed=seed, fixture_set='pilot', gait='unitree', **options)
out.write_text(job.xml)
import json
out.with_suffix('.stock.json').write_text(json.dumps(list(job.stock)))
print('wrote', out, len(job.xml), 'bytes', 'part families:', sorted({o['family'] for o in job.orders}))
