"""Assemble the success-selected diagnostic, independently of the three predeclared sources."""
from pathlib import Path
import json
out=Path(__file__).parent
spec=json.loads((out/'secondary-protocol.json').read_text())
results=[]
for source,seed in spec['pairs']:
    group=[]
    for cohort in [spec['baseline_cohort'],spec['cohort'],spec['additional_baseline_repeats']]:
        name=f'{cohort}-{seed}-head-rgbd-s{source:02d}'
        s=json.loads((out/(name+'-audit.json')).read_text())
        if cohort!=spec['baseline_cohort']:
            f=json.loads((out/(name+'-films.json')).read_text())
            assert f['all_views_http_range']==206 and len(f['views']['sha256'])==7 and f['policy_head']['unique_head_exposures']==s['head_frames']
        assert s['replay']['passed'] and s['replay']['max_command_delta']==0
        d={k:s[k] for k in ('run','seed','slots','family','physical','seeded_start_sha256','completed','drops','interventions','seconds','stop','cycle_if_unaided_s','head_frames','frames_with_removed')}
        d.update(cohort=cohort,contact_score=s['physical_row'],replayed_ticks=s['replay']['ticks'],
            recording='http://100.122.29.80:8770/history?run='+name+'&camera=grip')
        group.append(d)
    assert len({j['seeded_start_sha256'] for j in group})==1 and len({j['physical']['sha256'] for j in group})==1
    results.extend(group)
print([(r['run'],r['completed'],r['drops'],r['seconds']) for r in results])
(out/'secondary-pair-results.json').write_text(json.dumps(dict(scope=spec['selection'],runs=results),indent=2))
