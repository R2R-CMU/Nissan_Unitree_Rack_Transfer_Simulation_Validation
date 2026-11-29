"""Check matched start/fixture invariants and aggregate full-source sensor trials and films."""
import collections
import json
from pathlib import Path
from urllib.parse import quote
from urllib.request import urlopen
study=Path(__file__).parent
protocol=json.loads((study/'protocol.json').read_text())
rows=[];media=[];fixture=None;hist_counts={}
for source,seed,fam in protocol['starting_sources']:
    starts=[]
    for cohort in (protocol['existing_controls'],protocol['new_controls'],protocol['new_reduced']):
        name=f'{cohort}-{seed}-head-rgbd-s{source:02d}'
        audit=json.loads((study/f'{name}-audit.json').read_text())
        starts.append(audit['seeded_start_sha256'])
        if fixture is None:fixture=audit['physical']
        assert audit['physical']==fixture
        assert audit['family']==fam and audit['slots'][0]==source and audit['seed']==seed
        assert audit['replay']['passed'] and audit['replay']['max_command_delta']==0
        assert 'head' in audit['replay']['dark_camera_replay']['stop']
        url='http://100.122.29.80:8770/history?run='+quote(name)+'&camera=policy-head'
        with urlopen('http://100.122.29.80:8770/api/whole-body/history/'+quote(name),timeout=10) as r:
            h=json.load(r)
        assert h['run']['id']==name
        hist_counts[name]=len(h['views'])
        if cohort!=protocol['existing_controls']:
            f=json.loads((study/f'{name}-films.json').read_text())
            assert len(f['views']['sha256'])==7 and f['all_views_http_range']==206
            assert abs(f['views']['last_sim_s']-audit['seconds'])<.002
            assert f['policy_head']['unique_head_exposures']==audit['head_frames']
            media.append({'run':name,'last_sim_s':f['views']['last_sim_s'],'blender_views_verified':7,'head_images':audit['head_frames'],'fps':f['views']['fps']})
        row={k:audit[k] for k in ['run','family','slots','seed','completed','drops','interventions','stop','seconds','cycle_if_unaided_s','head_frames','frames_with_removed','unexpected_decoder_ids','training_episodes','hardware']}
        row['condition']=cohort
        row['replayed_motor_ticks']=audit['replay']['ticks'];row['history_url']=url
        rows.append(row)
    assert len(set(starts))==1
totals={}
for c in (protocol['existing_controls'],protocol['new_controls'],protocol['new_reduced']):
    subset=[r for r in rows if r['condition']==c]
    totals[c]={k:sum(r[k] for r in subset) for k in ['completed','drops','interventions','head_frames','replayed_motor_ticks']}
    totals[c]['orders']=len(subset)
    totals[c]['successful_cycle_seconds']=[r['cycle_if_unaided_s'] for r in subset if r['completed']]
(study/'matched-results.json').write_text(json.dumps(dict(totals=totals,runs=rows,identical_physics_for_all=fixture,new_movies=media,station_view_counts=hist_counts),indent=2))
print(totals,flush=True)
