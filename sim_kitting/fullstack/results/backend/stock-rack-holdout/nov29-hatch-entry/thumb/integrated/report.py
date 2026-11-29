"""Check the matched, uninterrupted shipment and every camera against the recorded physical run."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from xml.etree import ElementTree

import mujoco
import numpy as np

here = Path(__file__).resolve().parent
stock = here.parents[2]
sys.path[:0] = [str(stock/'nov29-no-part-tags'), str(stock/'nov29-tag-layout'), str(stock.parents[2])]
import trial
from verify_layout import count, physics_signature
from onboard_drop_audit import first_drop


def load(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open('rb') as f:
        return sha256(f.read()).hexdigest()


def assets(folder, root):
    scene = (folder/'scene.xml').read_text()
    tree = ElementTree.fromstring(scene)
    mesh = Path(tree.find('compiler').get('meshdir'))
    files = {}
    for node in tree.iter():
        if 'file' in node.attrib:
            path = Path(node.get('file'))
            if not path.is_absolute():
                path = mesh/path
            files[str(path.relative_to(root))] = digest(path)
    return scene.replace(str(root), 'ROOT'), files


def summarize(folder, score, receipt):
    prov = score['provenance']
    views = load(receipt)
    tape = load(folder/'sensor-replay.json')
    exposures = load(folder/'sensors/exposures.json')
    assert prov['audit_passed'] and prov['physics_resets'] == 0
    assert prov['vision']['gait'] == 'sonic-aisle' and score['kind'] == 'shipment'
    assert digest(folder/'trajectory.npz') == views['trajectory_sha256'] == prov['trajectory_sha256']
    assert set(views['views']) == {'wide','robot','source','destination','eye','head','grip','policy-head'}
    assert all(v['http'] == 206 and v['near_end_frame_decoded'] and abs(v['duration_s']-score['sim_seconds']) < .045
               for v in views['views'].values())
    assert tape['passed'] and tape['max_command_delta'] == 0 and tape['dark_camera_replay']['stop'] == 'head_localization_unavailable'
    assert digest(folder/'robot-bus.npz') == tape['robot_bus_sha256'] == prov['robot_bus_sha256']
    assert len(exposures) == tape['checked_exposures'] and all(x['camera'] == 'head' and x['depth_sha256'] for x in exposures)
    with np.load(folder/'trajectory.npz') as t, np.load(folder/'robot-bus.npz') as b:
        init = sha256(b''.join(t[k][0].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
        assert len(t['time']) == tape['ticks'] and np.allclose(t['time'], b['time'], atol=1e-5, rtol=0)
        assert np.all(b['wrist'] < 0) and np.all(np.isin(np.diff(t['order_index']), [0,1]))
        assert int(t['order_index'][-1])+1 == score['attempted']
        assert [p['t'] for p in exposures] == b['head'][b['head']>=0].tolist()
        trace = {k:t[k] for k in ('phase','time','order_index','qpos')}
        by_phase = {str(k):int(np.sum((t['order_index']==1)&(t['phase']==k))) for k in np.unique(t['phase'][t['order_index']==1])}
    model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    rows = score['by_order']
    assert len(rows) == score['requested'] == 15
    for i,row in enumerate(rows[:score['attempted']]):
        event = first_drop(model,trace,i,row['source'])
        assert bool(event) == row['drop']
        row['first_unsupported_drop'] = event
        if row['accepted']:
            assert row['in_assigned_pocket'] and row['physically_released'] and row['rest_speed_m_s'] < .025
    assert sum(r['accepted'] for r in rows) == score['completed_without_help']
    assert sum(r['operator_intervention'] for r in rows) == score['operator_interventions']
    return dict(run=folder.name, requested=score['requested'], attempted=score['attempted'],
                placed=score['completed_without_help'], drops=score['drops'], help=score['operator_interventions'],
                elapsed_s=score['sim_seconds'],stop=score['stop'],rows=rows,hardware=score['hardware'],
                training_episodes=score['training_episodes'],replay=tape,replay_ticks=tape['ticks'],views=views['views'],
                second_order_phases=by_phase,initial_state_sha256=init,real_time_factor=score['real_time_factor'])


p = load(here/'protocol.json')
dirs = [trial.runs/p[k] for k in ('baseline_run','run')]
trees = [trial.deployments/('onboard-frozen-'+p[k]) for k in ('baseline','candidate')]
scores = [load(f/'onboard-score.json') for f in dirs]
assert scores[0]['seed'] == scores[1]['seed'] == p['seed']
assert scores[0]['initial_pose'] == scores[1]['initial_pose']
assert load(dirs[0]/'work-order.json')['orders'] == load(dirs[1]/'work-order.json')['orders']
assert scores[0]['provenance']['policy_options'] == scores[1]['provenance']['policy_options']
a,b = [s['provenance']['code_sha256'] for s in scores]
assert a.keys() == b.keys()
assert [key for key in a if a[key]!=b[key]] == ['onboard_hatch_withdrawal.py']
assert b['onboard_hatch_withdrawal.py'] == (here/'frozen-program-sha256.txt').read_text().split()[0]
assert assets(dirs[0],trees[0]) == assets(dirs[1],trees[1])
assert (dirs[0]/'robot-calibration.xml').read_text().replace(str(trees[0]), 'ROOT') == (dirs[1]/'robot-calibration.xml').read_text().replace(str(trees[1]), 'ROOT')
physics = [physics_signature(f/'scene.xml') for f in dirs]
assert physics[0] == physics[1]
tags = [count(f/'scene.xml') for f in dirs]
assert tags[0] == tags[1] and len(tags[0]) == 94
arms = [summarize(dirs[0],scores[0],here.parent/(p['baseline_run']+'-views.json')),
        summarize(dirs[1],scores[1],here/(p['run']+'-views.json'))]
assert arms[0]['initial_state_sha256'] == arms[1]['initial_state_sha256']
for arm in arms:
    assert '5090' in arm['hardware']['physics_device'] and '14900K' in arm['hardware']['inference_device']
    assert not any(arm['training_episodes'].values())
with np.load(dirs[0]/'robot-bus.npz') as base, np.load(dirs[1]/'robot-bus.npz') as fresh:
    common = min(len(base['time']), len(fresh['time']))
    changed = np.flatnonzero(np.any(base['command'][:common] != fresh['command'][:common], axis=1))
    first = float(fresh['time'][changed[0]]) if len(changed) else None
matched = load(here/'matched-input.json')
assert matched['first_difference']['phase_before'] == 'lower' and matched['first_difference']['source'] == 9
contacts = load(here/'physical-grasp.json')
assert 'lower' not in arms[1]['second_order_phases'] and 'inspect_seated_hatch' not in arms[1]['second_order_phases']
obs = load(here/'lift-observations.json')
lift = obs['s09_lift_checks']
assert not obs['support_checks']['checks'] and not obs['postsettle_checks']
assert obs['replay'] == arms[1]['replay']
pair = dict(s09_lift_replay=dict(checks=len(lift), usable_in_hand_poses=sum(x['has_pose'] for x in lift),
                bilateral_encoder_confirmations=sum(x.get('bilateral_when_consulted') is True for x in lift)),
            seed=p['seed'], control=arms[0], candidate=arms[1], physics=physics[0], tag_count=len(tags[0]),
            same_sensor_input=matched, first_fresh_motor_difference_s=first, s09_candidate_grasp=contacts)
(here/'results.json').write_text(json.dumps(pair,indent=2)+'\n')
lines = ['# Full shipment with a check for shelf support', '',
         'The G1 placed the B-pillar in D08. It then requested help at the source rack because the head camera could not confirm that it had lifted the hatch. The robot never carried that hatch to D09. The other 13 parts remained unattempted.', '',
         '| Matched shipment | Placed / attempted / ordered | Dropped / attempted | Needed help / attempted | D08 cycle | S09 time to stop | Whole shipment |',
         '|---|---:|---:|---:|---:|---:|---:|']
for name,arm in zip(('Thumb controller','With shelf check and head inspection'),arms):
    x,y=arm['rows'][:2]
    lines.append(f"| {name} | {arm['placed']} / {arm['attempted']} / 15 | {arm['drops']} / {arm['attempted']} | {arm['help']} / {arm['attempted']} | {x['cycle_seconds']:.2f} s | {y['cycle_seconds']:.2f} s | {arm['elapsed_s']:.2f} s |")
s09=arms[1]['rows'][1]
q=arms[1]['hardware']['policy_update_ms']
lines += ['',f"The hatch rose {1000*s09['lift_m']:.1f} mm in the new run. The thumb and an opposing finger touched it for {contacts['close']['opposed_on_target']}/{contacts['close']['frames']} controller ticks during closure and {contacts['lift']['opposed_on_target']}/{contacts['lift']['frames']} during lift. Its largest unsupported descent was {1000*s09['unsupported_descent_m']:.1f} mm. Across {len(lift)} lift checks and 20 head exposures, the camera returned {sum(x['has_pose'] for x in lift)} in-hand poses and the encoder grip check confirmed opposing loads {sum(x.get('bilateral_when_consulted') is True for x in lift)} times. The original controller carried the hatch to the middle row and dropped it during release.",
          '',f"Both shipments started with the same robot and 15 part poses, velocities and motor controls. Their fresh motor commands first differed at {first:.3f} s. When the new controller received the original run's exact sensor input, its first {matched['identical_prefix_ticks']:,} decisions matched. It first chose to hold rather than open at {matched['first_difference']['seconds']:.3f} s. The matched full shipments do not establish a change in drop rate or cycle time.",
          '',f"Both runs used the original 94-tag racks, the G1 head camera, encoders and IMU. MuJoCo Warp ran on the RTX 5090, with inference on the i9-14900K. The candidate median/p95 policy update took {q['median']:.3f}/{q['p95']:.3f} ms. Training episodes were zero for human video, teleoperation and simulation. Jetson inference remains untested.",
          '',f"All {sum(a['replay_ticks'] for a in arms):,} combined motor decisions reproduced exactly from the recorded robot sensors. All 16 camera streams passed a near-end decode and duration check. The new run operated at {arms[1]['real_time_factor']:.3f} times real time for physics and control.",
          '', '[Open both shipments and choose a camera](http://100.122.29.80:8770/onboard?test=hatch-seat#rack-tests) · [Every order and camera](results.json) · [Recorded lift checks](lift-observations.json) · [The isolated D09 inspection](../release/inspection/routed/README.md) · [Predeclared test](protocol.json)']
(here/'README.md').write_text('\n'.join(lines)+'\n')
