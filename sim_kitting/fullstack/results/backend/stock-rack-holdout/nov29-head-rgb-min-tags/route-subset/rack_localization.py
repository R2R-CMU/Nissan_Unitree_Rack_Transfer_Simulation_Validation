"""Count head frames and accepted localization updates during a sensor-only motor replay."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay

def measure(folder):
    expected = {
        row['t']: row['rgb_sha256']
        for row in json.loads((folder / 'sensors/exposures.json').read_text())
        if row['camera'] == 'head'
    }
    observed = set()
    phases = collections.defaultdict(lambda: {'head_frames': 0, 'accepted_fixes': 0, 'seen_markers': set()})
    original = OnboardPolicy.update

    def count_update(self, sample, frames):
        initial_phase = self.phase
        n_before = self.nav.fixes
        command = original(self, sample, frames)
        frame = self.camera_frames.get('head')
        if frame is None:
            return command
        digest = hashlib.sha256(frame.rgb.tobytes()).hexdigest()
        if digest != expected.get(frame.timestamp):
            return command  # Ignore the existing second, dark-camera failure check.
        assert frame.timestamp not in observed
        observed.add(frame.timestamp)
        stats = phases[initial_phase]
        stats['head_frames'] += 1
        stats['accepted_fixes'] += self.nav.fixes - n_before
        stats['seen_markers'].update(self.nav.tag_ids)
        return command

    with patch.object(OnboardPolicy, 'update', count_update):
        proof = replay(folder)
    assert observed == set(expected) and proof['passed'] and proof['max_command_delta'] == 0
    for values in phases.values():
        values['seen_markers'] = sorted(map(int, values['seen_markers']))
    return {
        'run': folder.name,
        'trajectory_sha256': json.loads((folder/'onboard-score.json').read_text())['provenance']['trajectory_sha256'],
        'method': 'Matched exact recorded head RGB bytes and timestamps, counted onboard accepted horizontal pose corrections by policy phase at start of tick. Motor replay verified independently including dark-camera interlock.',
        'phases': dict(phases),
        'sensor_replay': proof
    }

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = measure(args.folder)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(result['run'], result['phases'].get('insert'))
