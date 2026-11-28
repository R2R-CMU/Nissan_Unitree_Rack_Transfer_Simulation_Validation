import json
from pathlib import Path
from collections import Counter
r=Path.home()/'.local/share/reel-to-real/onboard-frozen-l-clear/sim_kitting/fullstack/results/onboard'
rows=[]
for f in sorted(r.glob('top-*-a*/onboard-score.json')):
 d=json.load(open(f))
 if d['cohort'] not in ('top-look-aa','top-look-ac','top-receiver-ad','top-combined-ag'):continue
 rep=f.parent/'sensor-replay.json';film=f.parent/'recordings-final/film-verified.json';rec=f.parent/'policy-head.json'
 receipt=json.load(open(rep)) if rep.exists() else {};film_m=json.load(open(film)) if film.exists() else {}
 row={k:d[k] for k in ('run_id','profile','cohort','seed','sim_seconds','requested','attempted','accepted','completed_without_help','drops','operator_interventions','stop','training_episodes','hardware')};row.update(source=d['by_order'][0]['source'],destination=d['by_order'][0]['destination'],phase_at_failure=d['provenance']['vision'].get('events',[])[-1:] or None,empty_world_matches=receipt.get('passed'),replayed_commands=receipt.get('ticks'),replayed_exposures=receipt.get('checked_exposures'),maximum_motor_delta=receipt.get('max_command_delta'),head_camera_film=rec.exists(),seven_films_checked=film.exists(),number_of_views=len(film_m.get('sha256',{})),frames_per_view=film_m.get('frames'),trajectory_sha256=d['provenance']['trajectory_sha256'],frames_elapsed_through=film_m.get('last_sim_s'),ui='/onboard?trial='+d['run_id']);rows.append(row)
rollup={k:sum(x[k] for x in rows) for k in ('requested','attempted','accepted','completed_without_help','drops','operator_interventions')}
out=dict(scope='Ten full-source top-pocket work orders across four engineering configurations. Starts were deliberately matched across configurations.',rollup=rollup,terminations=dict(Counter(r['stop'] for r in rows)),all_replays_match=bool(rows) and all(o['empty_world_matches'] for o in rows),cases=rows)
Path('/tmp/r2r-top-ten-full-orders.json').write_text(json.dumps(out,indent=2)+'\n');print(rollup,out['terminations'],out['all_replays_match'])
