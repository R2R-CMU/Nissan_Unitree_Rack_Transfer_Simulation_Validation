"""Rack-inclusive pinch screen: the same tail pinch search as tail_pinch_check.py, but the bench carries the destination
rack D01 (all contact geoms, rack_full), so the screen sees the rack (thumb contacts are real, fixture and rack collisions
are rejected). Output: candidate list with digits, closures, quality and pad surfaces, plus the reject counts.

Usage: python -B tools/insert_study/pinch_rack_screen.py --out NEWDIR [--seeds 8] [--sections 6]
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ap = argparse.ArgumentParser()
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--seeds', type=int, default=8)
ap.add_argument('--sections', type=int, default=6)
ap.add_argument('--release-json', type=Path, default=Path(str(__import__('pathlib').Path(__file__).resolve().parents[2])) / 'validation/insert_tail_study/release_map_rest_poses.json')
a = ap.parse_args()
if a.out.exists():
    sys.exit('choose a new output directory')
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
from trimstack.grasp_pinch import tail_bench, tail_sections, tail_bank, pad_surface_mm, SEEDS
from trimstack.job import ROOT
_src = json.loads((Path(__file__).resolve().parents[2] / 'validation/insert_tail_study/tail_pinch/pinch_m90_candidates.json').read_text())
rest0 = np.asarray(_src['rest_world_m_wxyz'], float)
centre = np.asarray(_src['slot_centre_m'], float)
spec = {'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True, 'no_rack': False}
t0 = time.time()
b = tail_bench(ROOT, 'part1', rest0, centre, spec=spec)
rack_geoms = sum(1 for g in range(b.m.ngeom) if b.groups[g] == 0)
secs = tail_sections(b)
bank, rejects, evals = tail_bank(b, seeds=SEEDS[:a.seeds], max_sections=a.sections, sections=secs)
rows = []
for c in bank:
    surf = pad_surface_mm(b, c)
    rows.append(dict(id=c['id'], section=c['section'], quality=round(c['quality'], 3), approach_clear=c['approach_clear'],
                     digits=[x['digit'] for x in c['contacts']], closures={x['digit']: round(x['closure_fraction'], 3) for x in c['contacts']},
                     pad_surface_mm=surf, T_wrist_part=c['T_wrist_part'], open=c['open'], close=c['close']))
out = dict(scope='rack-inclusive pinch screen (destination D01, rack_full); same search as tail_pinch_check.py',
           rack_geoms=rack_geoms, seeds=SEEDS[:a.seeds], sections_searched=a.sections, sections_found=len(secs),
           evals=evals, rejects=dict(rejects), bank_size=len(bank), candidates=rows, seconds=round(time.time() - t0, 1))
a.out.mkdir(parents=True)
(a.out / 'pinch_rack_screen.json').write_text(json.dumps(out, indent=1, default=float))
print(json.dumps({k: out[k] for k in ('rack_geoms', 'sections_found', 'evals', 'rejects', 'bank_size', 'seconds')}, default=float), flush=True)
for r in rows:
    print(r['id'], r['digits'], r['closures'], r['quality'], r['pad_surface_mm'], flush=True)
