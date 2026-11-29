"""Summarize restored-phase measurements without presenting them as full orders."""
from pathlib import Path
import json
folder=Path(__file__).parent
rows=[]
for seed in (2946971498,170171903):
    pair=[json.loads((folder/f'{seed}-{i}.json').read_text()) for i in range(3)]
    assert len({p['initial_state_sha256'] for p in pair})==1
    assert all(p['max_action_delta']<1e-7 for p in pair)
    assert len({p['samples_replayed'] for p in pair})==1
    for p in pair:
        t0=next(e['t'] for e in p['events'] if e.get('event')=='stock_pillar_reinspect_outside')
        window=[r for r in p['onboard_observations'] if t0<=r['t']<=t0+2.]
        positive=[r for r in window if r['serial']]
        center=[r for r in positive if .25*640<=r['serial']['x']<=.8*640 and r['serial']['margin']>=22]
        final=p['independent_physical_scores'][-1]
        rows.append(dict(seed=seed,condition=p['condition'],identical_source_controls=p['samples_replayed'],
                matched_observation_window_s=2.,exposures_in_window=len(window),decodes=len(positive),with_clear_central_view=len(center),
                first_decode_after_trigger_s=round(positive[0]['t']-t0,3) if positive else None,
                best_marker_margin_px=round(max(r['serial']['margin'] for r in positive),1) if positive else None,
                finger_proxy_true_at_last_observation=p['onboard_observations'][-1]['pinch'],terminal=p['terminal'],
                final_independent_distance_mm=final['score_distance_mm'],final_independent_angle_deg=final['score_angle_deg']))
print(json.dumps(rows,indent=2))
