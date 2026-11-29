"""Refresh the station's static scorecard from the audited tag comparison and baseline."""
import argparse
import json
import os
import re
import tempfile
from pathlib import Path

STUDY = Path(__file__).resolve().parents[1] / 'fullstack/results/backend/stock-rack-holdout/nov29-all-cell-tag-comparison'
PAGE = Path(__file__).resolve().parent / 'static/onboard.html'
ENTRY = re.compile(r'(<script type="application/json" id="tag-layout-data">)(.*?)(</script>)', re.S)
VIEWS = {'head', 'wide', 'robot', 'eye', 'grip', 'source', 'destination', 'policy-head'}


def read(path):
    return json.loads(path.read_text())


def check(condition, message):
    if not condition:
        raise ValueError(message)


def normalize(row, run):
    check(row['run'] == run, f'Unexpected trial {row["run"]}')
    for key in ['drop', 'help', 'success']:
        check(type(row[key]) is bool, f'Invalid {run} {key}')
    check((row['cycle_s'] is not None) == row['success'], f'Invalid {run} cycle time')
    return {k: row[k] for k in ('run', 'drop', 'help', 'success', 'cycle_s', 'seconds', 'stop',
                                'hardware', 'training_episodes')}


def build(study):
    plan = read(study / 'protocol.json')
    check((plan['baseline'], plan['cohort'], plan['seed_block'], plan['profile']) ==
          ('stock-pilot-am', 'stock-tags94-ba', 911290101, 'head-rgbd'), 'Unexpected study')
    original = study.parent / 'nov29-full-rack'
    base = {o['source']: o for o in read(original / 'results.json')['orders']}
    movies = read(original / 'playback.json')
    results_path = study / 'results.json'
    results = read(results_path) if results_path.exists() else {'pairs': [], 'planned': 15, 'seed_block': plan['seed_block']}
    check((results['planned'], results['seed_block']) == (15, plan['seed_block']), 'Wrong comparison block')
    pairs = {p['source']: p for p in results['pairs']}
    check(len(pairs) == len(results['pairs']), 'Duplicate pairs')
    rows = []
    for order in sorted(plan['orders'], key=lambda o: o['destination']):
        src, dst, seed = (order[key] for key in ('source', 'destination', 'seed'))
        expected = lambda cohort: f'{cohort}-{seed}-head-rgbd-s{src:02d}'
        baseline = base[src]
        check((baseline['destination'], baseline['seed']) == (dst, seed), 'Wrong baseline start')
        playback = movies[baseline['run']]
        check(baseline['replay']['passed'] and set(playback) == VIEWS and
              all(v['near_end_frame_decoded'] and v['http'] == 206 for v in playback.values()), 'Unverified baseline')
        reference = normalize(dict(baseline, seconds=baseline['stop_seconds'], stop=baseline['result'],
                                   training_episodes=baseline['training']), expected(plan['baseline']))
        row = dict(order, part=baseline['part'], baseline=reference, reduced=None)
        if src in pairs:
            pair = pairs.pop(src)
            check((pair['destination'], pair['seed'], pair['part']) == (dst, seed, row['part']), 'Mismatched pair')
            for arm, cohort in [('baseline', plan['baseline']), ('reduced', plan['cohort'])]:
                trial = pair[arm]
                check(trial['replay_ticks'] > 0 and trial['head_exposures'] > 0 and
                      trial['replay_max_command_delta'] == 0 and trial['camera_views'] == len(VIEWS),
                      'Replay or recording verification incomplete')
                arm_data = normalize(trial, expected(cohort))
                if arm == 'baseline':
                    check(all(arm_data[k] == reference[k] for k in ('success', 'drop', 'help', 'cycle_s', 'stop')),
                          'Conflicting baseline score')
                row[arm] = arm_data
        rows.append(row)
    check(not pairs and {r['destination'] for r in rows} == set(range(1, 16)) and
          {r['source'] for r in rows} == set(range(1, 16)) and len(rows) == 15, 'Invalid order list')
    return {'seed_block': plan['seed_block'], 'rows': rows}


def publish(study, page):
    data = build(study)
    page_text = page.read_text()
    match = ENTRY.search(page_text)
    check(match is not None and len(ENTRY.findall(page_text)) == 1, 'Missing or duplicate scorecard on page')
    old = json.loads(match[2])
    old_count = sum(bool(r['reduced']) for r in old.get('rows', []))
    paired = sum(bool(r['reduced']) for r in data['rows'])
    check(paired >= old_count, 'Incomplete input would remove published pairs')
    safe = json.dumps(data, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    fresh = page_text[:match.start(2)] + safe + page_text[match.end(2):]
    if fresh != page_text:
        with tempfile.NamedTemporaryFile(mode='w', dir=page.parent, delete=False) as out:
            out.write(fresh)
            name = out.name
        try:
            os.chmod(name, page.stat().st_mode & 0o777)
            os.replace(name, page)
        finally:
            Path(name).unlink(missing_ok=True)
    return paired


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, default=STUDY)
    parser.add_argument('--page', type=Path, default=PAGE)
    args = parser.parse_args()
    print(f'{publish(args.study, args.page)}/15 verified pairs')
