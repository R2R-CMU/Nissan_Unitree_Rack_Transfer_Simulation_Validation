"""Read the online controller's own counters after each run. The raw-image audit is independent."""
import json
from pathlib import Path


def collect(folder, runs):
    protocol = json.loads((folder / 'protocol.json').read_text())
    secondary = json.loads((folder / 'secondary-protocol.json').read_text())
    starts = [row[:2] for row in protocol['starting_sources']] + secondary['pairs']
    summaries = {}
    for source, seed in starts:
        for cohort in (protocol['existing_controls'], protocol['new_controls'], protocol['new_reduced']):
            trial = f'{cohort}-{seed}-head-rgbd-s{source:02d}'
            score = json.loads((runs / trial / 'onboard-score.json').read_text())
            vision = score['provenance']['vision']
            assert vision['gait'] == 'sonic-aisle'
            if score['completed_without_help']:
                assert vision['sonic_tracker_calls'] > 0
            assert vision['profile'] == 'head-rgbd' and set(vision['camera_captures']) == {'head'}
            summaries[trial] = {
                'head_exposures': vision['camera_captures']['head'],
                'accepted_head_localizations': vision['head_tag_fixes'],
                'part_fix_counters': vision['part_fixes'],
                'gait': vision['gait'],
                'sonic_tracker_calls': vision['sonic_tracker_calls'],
                'proprioception': vision['proprioception'],
            }
    (folder / 'runtime-observations.json').write_text(json.dumps(summaries, indent=2) + '\n')


if __name__ == '__main__':
    import sys
    collect(Path(__file__).parent, Path(sys.argv[1]))
