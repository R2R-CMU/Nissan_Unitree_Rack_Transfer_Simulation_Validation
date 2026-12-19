"""Clearance audit for the c80 insert and retract (KINEMATIC; no simulation).

For each depth (trailing-end setback mm; planned end +6.0) and hand state (closed = the insert posture; open = the same
posture with the fingers opened), reports the minimum distance from every hand/wrist body to the rack bodies (with the rack
geom and its body), for two tracks: the insert track (as planned) and the retract (straight back-out along -x from the
release posture, as planned by the planner).
Usage: clearance_audit.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, N_INSERT, N_MOVE, SETBACK_M, PART_QUERY_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)


def per_body(pl, q):
    m, d = pl.m, pl.arm.d
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    best = {}
    for g in pl.hand_geoms:
        for r in pl.rack_geoms:
            dist = mj.mj_geomDistance(m, d, int(g), int(r), PART_QUERY_M, np.zeros(6))
            hb = m.body(m.geom_bodyid[g]).name
            if hb not in best or dist < best[hb][0]:
                best[hb] = (float(dist), m.geom(r).name, m.body(m.geom_bodyid[r]).name)
    return best


def summarise(pl, qs):
    worst = {}
    for q in qs:
        for hb, (dist, rg, rb) in per_body(pl, q).items():
            if hb not in worst or dist < worst[hb][0]:
                worst[hb] = (round(1e3 * dist, 2), rg, rb)
    return dict(sorted(((k, dict(min_mm=v[0], rack_geom=v[1], rack_body=v[2])) for k, v in worst.items()),
                       key=lambda kv: kv[1]['min_mm'])[:6])


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for dep in (-45.9, -35.9, -25.9, -15.9, -5.9, PLANNED_MM):
        pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
        calls = []
        orig = pl._ik_track
        def spy(q, poses, torso=None, _o=orig):
            r = _o(q, poses, torso); calls.append(r); return r
        pl._ik_track = spy
        rec = dict(setback_mm=dep)
        try:
            pl.plan(q_hold, T, cand, stop_insert=True, place=False, insert_depth_m=(dep - PLANNED_MM) * 1e-3, stop_m=-1.0)
            rec['plan_ok'] = True
        except Unreachable:
            rec['plan_ok'] = False
        rec['failure'] = pl.report.get('failure')
        pl._ik_track = orig
        ins = [c for c in calls if len(c) == N_INSERT]
        ret = [c for c in calls if len(c) == N_MOVE]
        if ins:
            rec['insert_closed'] = summarise(pl, [np.asarray(q) for q in ins[0]])
            opened = pl.arm.fingers_q(cand['open'])
            qo = [np.r_[np.asarray(q)[:-7], opened] for q in ins[0]]
            rec['insert_open'] = summarise(pl, qo)
        if len(ret) == 3:   # pitch raise, retract, walk (all 24 postures): the retract is the middle track
            rec['retract_track_fingers_as_planned'] = summarise(pl, [np.asarray(q) for q in ret[1]])
        rows.append(rec)
        print(json.dumps({k: rec.get(k) for k in ('setback_mm', 'plan_ok', 'failure')})[:200], flush=True)
    out.write_text(json.dumps(dict(scope='c80 clearance audit (kinematic): per-body minima, insert closed/open, retract',
                                   rows=rows), indent=1))
    print('wrote', out)


if __name__ == '__main__':
    main()
