"""Summarize only scored work orders, verified complete camera films and raw-input replays."""
from pathlib import Path
import json, argparse
from hashlib import sha256
from statistics import median
p=argparse.ArgumentParser()
p.add_argument('root',type=Path)
p.add_argument('out',type=Path)
p.add_argument('--cohort',default='common-cart-u')
p.add_argument('--expected',default=4,type=int)
args=p.parse_args()
def checksum(path):return sha256(path.read_bytes()).hexdigest()
rows=[]
for f in sorted(args.root.glob(args.cohort+'-*-shipment/onboard-score.json')):
 d=f.parent;t=json.loads(f.read_text());r=json.loads((d/'sensor-replay.json').read_text())
 film_file=next(d.glob('recordings*/film-verified.json'));film=json.loads(film_file.read_text())
 head=json.loads((d/'policy-head.json').read_text())
 assert r['passed'] and r['max_command_delta']==0 and r['robot_bus_sha256']==t['provenance']['robot_bus_sha256']
 assert t['provenance']['audit_passed'] and len(film['sha256'])==7
 assert film['trace_sha256']==t['provenance']['trajectory_sha256']
 assert head['trajectory_sha256']==film['trace_sha256'] and head['sha256']==checksum(d/'policy-head.mp4')
 assert head['unique_head_exposures']==r['checked_exposures'] and head['frames']==film['frames']
 assert abs(head['duration_s']-t['sim_seconds'])<=1/head['fps']+.002
 req=t['requested'];attempted=t['attempted']
 phases={}
 for o in t['by_order']:
  if o['attempted']: phases['S%02d'%o['source']]=dict(family=o['family'],stop=o['stop'],success=o['accepted'],help=o['operator_intervention'],seconds=o['cycle_seconds'],position_mm=o['position_error_mm'],attitude_deg=o['angular_error_deg'],lift_m=o['lift_m'])
 row={k:t[k] for k in ('run_id','cohort','profile','seed','requested','attempted','accepted','drops','completed_without_help','operator_interventions','stop','sim_seconds','real_time_factor','training_episodes')}
 row.update(untouched=req-attempted,policy_ms=t['hardware'].get('policy_update_ms'),hardware=t['hardware'],orders=phases,
     blank_world_motor_steps=r['ticks'],actual_camera_exposures=r['checked_exposures'],all_command_targets_reproduced=True,full_camera_angles=list(film['sha256']),movie_seconds=film['encoded_s'],encoded_frames_per_angle=film['frames'],head_movie_sha256=checksum(d/'policy-head.mp4'),trajectory_sha256=film['trace_sha256'])
 rows.append(row)
if len(rows)!=args.expected:raise ValueError('Awaiting scores or replay receipts')
out={'cohort':args.cohort,'orders':rows,'totals':{k:sum(r[k] for r in rows) for k in ('requested','attempted','accepted','drops','completed_without_help','operator_interventions','untouched')}}
cycles=[o['seconds'] for r in rows for o in r['orders'].values() if o['success'] and not o['help']]
out['autonomous_individual_cycle_seconds']=cycles
out['median_autonomous_cycle_seconds']=median(cycles) if cycles else None
args.out.write_text(json.dumps(out,indent=2)+'\n')
