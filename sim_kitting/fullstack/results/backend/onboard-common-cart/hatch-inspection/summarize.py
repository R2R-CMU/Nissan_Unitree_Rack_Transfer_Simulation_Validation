"""Summarize completed counterfactual branches. Each starts from a recorded physical state."""
import json
from pathlib import Path

folder = Path(__file__).parent
results = []
for file in sorted(folder.glob('r2r-hatch-check-*-warp.json')):
    trial = json.loads(file.read_text())
    terminal = trial['last_physical_observation']
    source, mode = file.stem.removeprefix('r2r-hatch-check-').removesuffix('-warp').rsplit('-', 1)
    held_samples = [row for row in trial['checks'] if row['phase'] == 'hold_hatch_for_operator']
    results.append({
        'source': source, 'guarded': mode == 'guard', 'incoming_trace_sha256': trial['source_trace_sha256'],
        'start_tick': trial['restored_tick'], 'start_sim_s': trial['restored_time'],
        'terminal_sim_s': trial['checks'][-1]['t'], 'terminal_phase': trial['phase'],
        'autonomously_confirmed': trial['accepted'] is not None,
        'time_of_autonomous_confirmation_s': trial['accepted'],
        'floor_contact_steps': trial['floor_ticks'], 'part_height_m': terminal['height'],
        'thumb_and_another_finger_at_stop': terminal['held'],
        'supported_grip_samples_during_hold': sum(row['held'] for row in held_samples),
        'number_of_hold_samples': len(held_samples),
        'terminal_position_error_mm': trial['checks'][-1]['target_mm'],
        'terminal_orientation_error_deg': trial['checks'][-1]['angle'],
        'accepted_guard_observations': [e for e in trial['optical'] if e.get('grip_gap_mm') is not None],
    })
for source in {row['source'] for row in results}:
    pair = [(row['incoming_trace_sha256'], row['start_tick']) for row in results if row['source'] == source]
    if len(set(pair)) != 1:
        raise ValueError(f'Initial states differ for {source}')
(folder/'summary.json').write_text(json.dumps({'scope': 'Diagnostic releases only. An operator stop never counts as a completed transfer.', 'branches': results}, indent=2)+'\n')
