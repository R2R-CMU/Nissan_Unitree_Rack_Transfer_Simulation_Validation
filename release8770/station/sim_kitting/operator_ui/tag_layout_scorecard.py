"""Refresh the station's static scorecard from the audited tag comparison and baseline."""
import argparse
import fcntl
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


def matched_rows(study, rows, baseline_cohort, reduced_cohort, expected_orders):
    plan_path = study / 'protocol.json'
    if not plan_path.is_file():
        check(not (study / 'results.json').exists(), 'Results without a protocol')
        return rows
    plan = read(plan_path)
    check((plan['baseline'], plan['cohort'], plan['seed_block'], plan['profile']) ==
          (baseline_cohort, reduced_cohort, 911290101, 'head-rgbd'), 'Unexpected study')
    check({(o['source'],o['destination'],o['seed']) for o in plan['orders']} == expected_orders and
          len(plan['orders']) == 15, 'Different work orders')
    results_path = study / 'results.json'
    if not results_path.exists():
        return rows
    results = read(results_path)
    check((results['planned'], results['seed_block']) == (15, plan['seed_block']), 'Wrong comparison block')
    pairs = {p['source']: p for p in results['pairs']}
    check(len(pairs) == len(results['pairs']), 'Duplicate pairs')
    for row in rows:
        src, dst, seed = (row[key] for key in ('source','destination','seed'))
        if src not in pairs:
            continue
        pair = pairs.pop(src)
        check((pair['destination'], pair['seed'], pair['part']) == (dst, seed, row['part']), 'Mismatched pair')
        for arm, cohort in [('baseline', baseline_cohort), ('reduced', reduced_cohort)]:
            trial = pair[arm]
            check(trial['replay_ticks'] > 0 and trial['head_exposures'] > 0 and
                  trial['replay_max_command_delta'] == 0 and trial['camera_views'] == len(VIEWS),
                  'Replay or recording verification incomplete')
            arm_data = normalize(trial,f'{cohort}-{seed}-head-rgbd-s{src:02d}')
            reference = row[arm]
            if reference is not None:
                check(all(arm_data[k] == reference[k] for k in ('run','success','drop','help','cycle_s','stop')),
                      'Conflicting scores for the same trial')
            row[arm] = arm_data
    check(not pairs, 'Comparison contains unplanned pairs')
    return rows


def build(study):
    root = study.parent.parent if study.name == 'all-cells' else study.parent
    original = root / 'nov29-full-rack'
    original_study = root / 'nov29-all-cell-tag-comparison'
    fixed_study = root / 'nov29-no-part-tags/all-cells'
    plan = read(original_study / 'protocol.json')
    base = {o['source']: o for o in read(original / 'results.json')['orders']}
    movies = read(original / 'playback.json')
    rows = []
    for order in sorted(plan['orders'], key=lambda o: o['destination']):
        src, dst, seed = (order[key] for key in ('source', 'destination', 'seed'))
        baseline = base[src]
        check((baseline['destination'], baseline['seed']) == (dst, seed), 'Wrong baseline start')
        playback = movies[baseline['run']]
        check(baseline['replay']['passed'] and set(playback) == VIEWS and
              all(v['near_end_frame_decoded'] and v['http'] == 206 for v in playback.values()), 'Unverified baseline')
        reference = normalize(dict(baseline, seconds=baseline['stop_seconds'], stop=baseline['result'],
                                   training_episodes=baseline['training']),f'stock-pilot-am-{seed}-head-rgbd-s{src:02d}')
        rows.append(dict(order,part=baseline['part'],baseline=reference,reduced=None))
    check({r['destination'] for r in rows} == set(range(1, 16)) and
          {r['source'] for r in rows} == set(range(1, 16)) and len(rows) == 15, 'Invalid order list')
    orders = {(r['source'],r['destination'],r['seed']) for r in rows}
    matched_rows(original_study,rows,'stock-pilot-am','stock-tags94-ba',orders)
    fixed_rows = [dict(r,baseline=r['reduced'],reduced=None) for r in rows]
    matched_rows(fixed_study,fixed_rows,'stock-tags94-ba','stock-noparttag-bb',orders)
    return {'seed_block': plan['seed_block'], 'rows': rows, 'fixed_rows': fixed_rows}


def publish(study, page):
    # Both study publishers may finish a pair at once. Serialize the snapshot update.
    folder = os.open(page.parent, os.O_RDONLY)
    try:
        fcntl.flock(folder, fcntl.LOCK_EX)
        return publish_locked(study,page)
    finally:
        os.close(folder)


def publish_locked(study, page):
    data = build(study)
    page_text = page.read_text()
    match = ENTRY.search(page_text)
    check(match is not None and len(ENTRY.findall(page_text)) == 1, 'Missing or duplicate scorecard on page')
    old = json.loads(match[2])
    counts = {}
    for group in ('rows','fixed_rows'):
        prior = sum(bool(r['reduced']) for r in old.get(group, []))
        counts[group] = sum(bool(r['reduced']) for r in data[group])
        check(counts[group] >= prior, 'Incomplete input would remove published pairs')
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
    return counts['fixed_rows' if study.name=='all-cells' else 'rows']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, default=STUDY)
    parser.add_argument('--page', type=Path, default=PAGE)
    args = parser.parse_args()
    print(f'{publish(args.study, args.page)}/15 verified pairs')
