"""Closed-loop handover check for TRIM_ONE_CONTROLLER: the walker (leg-2 skill) hands over to the destination approach,
then the dock hold. Plant: the workcell model. Sensors: joints, rates, pelvis gyro, specific force from gravity only.
Usage: TRIM_MODELS=<weights> [TRIM_ROOT=<workcell>] python -B one_controller_harness.py OUT.json"""
"""Offline closed-loop handover check: walker (leg-2 skill) -> destination approach, one stage change, flag from env.
Plant: the workcell MuJoCo model; torques from the policy-side PD laws; sensors from the plant (joints, rates, gyro, specific force)."""
import json, os, sys
import numpy as np
import mujoco as mj
from pathlib import Path
from trimstack import navigation as nav
from trimstack.navigation import Mission
from trimstack.approach import start_qpos
from trimstack.unloaded import _joint_set, sonic

ROOT = os.environ['TRIM_ROOT']
WEIGHTS = os.environ['TRIM_MODELS']
OUT = sys.argv[1]

mission = Mission(ROOT, WEIGHTS)
m = mission.m
plant = mj.MjData(m)
plant.qpos[:] = start_qpos(ROOT)
mj.mj_forward(m, plant)
qa, va, lim = _joint_set(m)
ts = {}
def sensors():
    q = plant.qpos[3:7]
    R = np.zeros(9); mj.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    acc = R.T @ np.array([0., 0., 9.81])   # specific force from gravity only (no body acceleration)
    return plant.qpos[7:50].copy(), plant.qvel[6:49].copy(), plant.qvel[3:6].copy(), acc

def walker_torque(skill):
    j, r, g, a = sensors()
    dq = skill.data
    dq.qpos[3:7] = plant.qpos[3:7]; dq.qpos[7:] = j
    dq.qvel[6:] = r; dq.qvel[3:6] = g
    tq = skill.job.kp * (skill.job.targetq - plant.qpos[qa]) - skill.job.kd * plant.qvel[va]
    return np.clip(tq, lim[:, 0], lim[:, 1])

# walker: leg-2 skill from the start pose; policy odometry seed as in the mission
q0 = plant.qpos.copy()
skill = mission._new_skill(np.array([1., 0., 0., 0.]), -1.45, 1.2725, 1.45, 0., q0[7:50].copy())
mission.stage = 'leg2_skill'
# the walker's own fresh job must not inherit a stale leg command; SONIC runs on its own 20 ms grid
legs = skill.job.leg_a
rec = dict(t=[], tau=[], phase=[])
NETWORK = {'net': None}
def net_row(net):
    lr = getattr(net, 'last_request', None) or {}
    ref = net.reference
    ryaw = None
    if ref is not None and len(ref):
        k = min(int(net.age * 30), len(ref) - 1)
        R = sonic.rotation(ref[k, 3:7])
        ryaw = float(np.arctan2(R[1, 0], R[0, 0]))
    return dict(facing=lr.get('facing'), wz=(lr.get('twist') or [None, None, None])[2], mode=lr.get('mode'),
                speed=lr.get('speed'), replanned=lr.get('replanned'), ref_yaw=ryaw, plans=net.plans, age=float(net.age))
def tick(t, tau, phase):
    rec['t'].append(round(t, 3)); rec['tau'].append(np.asarray(tau[:43], float)); rec['phase'].append(phase)
    rec.setdefault('net', []).append(net_row(NETWORK['net']) if NETWORK['net'] is not None else None)

NETWORK['net'] = skill.network
schedule = [(0.0, 1.0, 'stand', [0., 0., 0.]), (1.0, 3.0, 'walk', [.2, 0., 0.]), (3.0, 4.5, 'settle', [0., 0., 0.])]
n = 0
for t0, t1, name, twist in schedule:
    for k in range(int(round((t1 - t0) * 1000))):
        t = t0 + k * .001
        ms = int(round(t * 1000)); mission.ms = ms
        if ms % 20 == 0:
            skill.network.command(np.array(twist, float))
        tau = walker_torque(skill)
        tick(t, tau, name)
        plant.ctrl[:43] = tau
        mj.mj_step(m, plant)

# handover: the stage change under test
t_h = 4.5
mission.ms = int(round(t_h * 1000))
tracker_before = dict(id=id(skill.network.tracker), hist=len(skill.network.tracker.history), plans=skill.network.plans,
                      net=id(skill.network), job=id(skill.job))
mission._start_dest()
dest = mission.dest
NETWORK['net'] = dest.network
ident = dict(before=tracker_before, dest_net=id(dest.network), dest_job=id(dest.job), dest_tracker=id(dest.network.tracker),
             dest_plans0=dest.network.plans, dest_hist0=len(dest.network.tracker.history))
for k in range(500):
    t = t_h + k * .001
    ms = int(round(t * 1000)); mission.ms = ms
    j, r, g, a = sensors()
    tau_out, status = mission.step(t, j, r, g, a, None, None)
    tick(t, tau_out, 'dest_approach')
    if status.get('fail'):
        ident['fail_at_ms'] = k; ident['fail_reason'] = status.get('reason')
        break
    plant.ctrl[:43] = tau_out
    mj.mj_step(m, plant)
# docked hold (stage 'docked' as set by the carry at dock-ready): the legs must stay on the shared targets, never zeros
mission.stage = 'docked'
dock_legs = []
# the harness has no rack depth, so the dest never reaches its transition: put it into the hold the transition ends in
dd = mission.dest
dd.reason = ''
dd.nom = dd._estimated_pose()
dd.bank = (np.tile(dd.d.qpos[dd.qa], (45, 1)), np.zeros((45, 43)))
dd.ramp = dd.t
dd.stage = 'hold (harness: no depth, transition set by hand)'
ident['docked_setup'] = 'manual ramp hold (no depth in harness)'
for k in range(300):
    t = t_h + 0.5 + k * .001
    mission.ms = int(round(t * 1000))
    j, r, g, a = sensors()
    tau_d, status = mission.step(t, j, r, g, a, None, None)
    dock_legs.append(np.abs(np.asarray(tau_d)[legs]).max())
    tick(t, tau_d, 'docked')
    plant.ctrl[:43] = tau_d
    mj.mj_step(m, plant)
ident['docked_min_leg_abs_max'] = float(min(dock_legs))
ident['docked_fail'] = status.get('fail'); ident['docked_reason'] = status.get('reason'); ident['dest_reason'] = mission.dest.reason; ident['dest_ready'] = mission.dest.ready; ident['dest_stage'] = mission.dest.stage
ident['after'] = dict(net=id(mission.dest.network), tracker=id(mission.dest.network.tracker),
                      hist=len(mission.dest.network.tracker.history), plans=mission.dest.network.plans, calls=mission.dest.network.tracker.calls)
T = np.array(rec['tau']); P = rec['phase']
dl = np.abs(np.diff(T[:, :43], axis=0))[:, legs]
dleg = dl.max(axis=1)                     # per-ms largest leg step
ph = np.array(P[1:])
walk_ref = dleg[ph == 'walk']
h = int(np.where(ph == 'dest_approach')[0][0]) if (ph == 'dest_approach').any() else None
out = dict(net_rows=rec.get('net'), flag=nav.ONE_CONTROLLER, ident=ident,
           handover_step_max_leg=float(dleg[h]) if h is not None else None,
           handover_window_max=float(dleg[h:h + 300].max()) if h is not None else None,
           handover_step_per_leg=(np.abs(T[h + 1, legs] - T[h, legs]).round(2).tolist() if h is not None else None),
           walk_p999=float(np.percentile(walk_ref, 99.9)), walk_max=float(walk_ref.max()), walk_n=int(walk_ref.size),
           settle_p999=float(np.percentile(dleg[ph == 'settle'], 99.9)),
           dest_first_ms_steps=[round(float(x), 3) for x in dleg[h:h + 5]] if h is not None else None)
json.dump(out, open(OUT, 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in ('flag', 'handover_step_max_leg', 'walk_p999', 'walk_max', 'walk_n')}))
print(json.dumps(out['ident'], default=str))
