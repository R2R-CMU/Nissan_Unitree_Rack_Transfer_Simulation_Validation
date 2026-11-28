"""Report each continuous rack order once, with denominators for the Nissan measures."""
from pathlib import Path
import hashlib
import json
import statistics
import numpy as np

HERE=Path(__file__).resolve().parent
RESULTS=HERE/'results'

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def attitude_from_trace(folder,summary):
    from .blender_model import recorded_model
    from .physics import rz
    import mujoco
    model=recorded_model(folder/'scene.xml');d=mujoco.MjData(model)
    with np.load(folder/'trajectory.npz',allow_pickle=False) as tr:
        d.qpos[:]=tr['qpos'][-1]
    mujoco.mj_kinematics(model,d)
    poses=[]
    inv=summary['inventory']
    for o in summary['orders']:
        if inv['target'][o['target']]!=o['unit']:continue
        basis=rz(-np.pi/2)@d.body(o['unit']).xmat.reshape(3,3)
        # The local shell was horizontal at loading. Edge-on means its normal
        # is horizontal now. Full yaw/roll error is reported when available.
        tilt=np.rad2deg(np.arcsin(np.clip(abs(basis[2,2]),0,1)))
        poses.append(dict(cell=o['target']+1,unit=o['unit'],edge_on_error_deg=round(float(tilt),1)))
    return poses

def trial(path):
    r=json.loads(path.read_text());t=r['transfers'];valid=[u for u in t if u['success']]
    if 'layout' in r and r['layout'] not in ('compact','compact perpendicular racks'):
        raise ValueError(f'Unexpected rack layout in {path}')
    phy=r.get('physics',r.get('backend',{}))
    if not isinstance(phy,dict):phy={}
    gait=r.get('controller',{}).get('gait',r.get('locomotion','unitree'))
    gpu=phy.get('device_name',phy.get('device','CPU'))
    trace=path.parent/'trajectory.npz';sha=r.get('trajectory_sha256') or (digest(trace) if trace.is_file() else digest(path))
    profile=path.parent.name
    if (path.parent/'scene.xml').is_file() and trace.is_file():
        orientation=attitude_from_trace(path.parent,r)
    else:orientation=None
    complete=bool(r['success'])
    if orientation is not None and complete:
        complete=len(orientation)==r['orders_requested'] and all(x['edge_on_error_deg']<=15 for x in orientation)
    checks=r.get('final_pocket_checks')
    if checks is not None and complete:
        complete=all(c['upright'] and c['sole_occupant'] for c in checks)
    return dict(run=profile,source=str(path.relative_to(HERE)),gait=gait,device=gpu,seed=r['seed'],
                requested=r['orders_requested'],attempted=r['orders_attempted'],accepted=len(valid),
                pending=r['orders_requested']-r['orders_attempted'],in_correct_cells=r['correctly_occupied_targets'],
                complete=complete,stop=r['final_phase'],drop_count=sum(x['part_dropped'] for x in t),
                explicit_help_requests=sum(bool(x.get('operator_request')) for x in t),terminal_stops=int(not r['success']),
                accepted_cycle_s=[round(x['order_duration_s'],2) for x in valid],elapsed_sim_s=r['t'],
                families_placed=[x['part'] for x in valid],end_orientation=orientation,
                final_checks=r.get('final_pocket_checks'),left_contact_steps=sum(r.get('hand_stock_contact_audit',{}).get('left_by_unit',[])) if 'hand_stock_contact_audit' in r else None,
                tag_fixes=r.get('optical_fixes'),physics_steps=phy.get('steps'),right_hand_only_commanded=True,
                physics_resets=r['physics_resets'],gait_resets=r['gait_resets'],trajectory_sha256=sha)

def main():
    rows=[];digests=set()
    groups=('compact-cuda','compact-warp-runs','compact-native','compact-native-runs','compact-ui','workstation-v4-s08','workstation-v4-clearance','crossed-poses','cycle-time','finger-exit','all-shelves')
    candidates=[path for group in groups for path in sorted((RESULTS/group).glob('*/summary.json'))]
    for path in candidates:
        row=trial(path)
        if row['trajectory_sha256'] not in digests:
            rows.append(row);digests.add(row['trajectory_sha256'])
    gpu=[r for r in rows if '5090' in r['device']]
    full=[r for r in gpu if r['requested']==15]
    message=f'Of {len(full)} completed 15-part experiments on the RTX 5090, {sum(r["complete"] for r in full)} filled every requested cell.'
    if gpu:message+=f' The longest accepted sequence on that GPU was {max(r["accepted"] for r in gpu)}.'
    singles=[r for r in rows if '/workstation-v4-s08/' in r['source']]
    if singles:
        message+=f' The original B-pillar withdrawal passed {sum(r["complete"] for r in singles)} of {len(singles)} stock poses at the same robot start.'
    cleared=[r for r in rows if '/workstation-v4-clearance/seed-' in r['source']]
    if cleared:
        message+=f' The revised withdrawal passed {sum(r["complete"] for r in cleared)} of {len(cleared)} matched poses.'
    report=dict(display=message,scope='Two perpendicular compact racks. Development batches using different control and fixture revisions. No pooled estimate of industrial reliability.',
                film_caption='Recorded on the two-rack fixture. The final frame shows the measured outcome.',runs=rows,
                kpi_notes=dict(drops='Dropped parts / attempted transfers. Unattempted items are listed separately.',
                               intervention='Explicit assistance requests are recorded. A terminal stop also requires an operator to restart work. Pause/resume during the UI test is separate.',
                               cycle_time='Simulated seconds per accepted transfer. Elapsed_sim_s also includes unsuccessful attempts and travel.',
                               training='Zero new teleoperation or human-video episodes in these execution trials. SONIC and Unitree gait weights are pretrained. Engineering trial counts differ from training episodes.',
                               compute='RTX 5090 executes Warp physics and Blender rendering. SONIC ONNX inference and control code run on the CPU of the same workstation. Edge-device inference has not been timed.'))
    (RESULTS/'batch-qualification.json').write_text(json.dumps(report,indent=2)+'\n')
    lines=['# Compact rack experiments','',message,'','Each row is one uninterrupted operator order or test run. A placement requires grip, loaded walking, release and support in the requested cell. Each trace also records the final edge-on angle where available. Different development versions appear separately.','','| Engine and gait | Experiment | Orders requested | Attempted | Placements accepted | Drops | Stop |','|---|---|---:|---:|---:|---:|---|']
    for r in rows:lines.append(f"| {r['device']} · {r['gait']} | [{r['run']}]({r['source']}) | {r['requested']} | {r['attempted']} | {r['accepted']} | {r['drop_count']} | {r['stop'].replace('_',' ')} |")
    lines+=['','## Nissan measures','']+['- '+s for s in report['kpi_notes'].values()]+['','The floor and rack are fixed. Part dimensions, masses, friction, camera mounting and grasp features still need measurements from Nissan. Only the upright two-rack fixture appears in the table. The source and target each have five columns on three levels.','', '[Nissan KPI scorecard](NISSAN-KPIS.md) · [Per-run cycle times, inventory, orientation, hand contact and file hashes](results/batch-qualification.json) · [Navigation camera replay](results/compact-camera-coverage.json) · [Source docking camera check](results/compact-camera-source-docking.json) · [Station guide](README.md)']
    (HERE/'RESULTS.md').write_text('\n'.join(lines)+'\n')
    print(message)
if __name__=='__main__':main()
