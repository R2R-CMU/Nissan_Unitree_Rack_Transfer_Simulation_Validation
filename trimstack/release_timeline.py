"""No-physics timeline of the CAND-T release (S0-13). Stage 1 checks and the release plan only; no physics is stepped.

usage: python -B -I trimstack/release_timeline.py --store EMPTY_DIR --table JOINED.npz --start START.npz --start-row 0
       --quiet-recording RECORDING.npz [--release-order all] [--stand-s 4] [--foot-check]
Every path is an argument. The settle has no physics here, so it is shown at its SETTLE_MAX_S bound; the real run records
the measured settle in run.json. Speeds and accelerations are the executed (planned) rows, checked against the limits."""
import argparse, json, sys
from pathlib import Path
import numpy as np

WT = Path(__file__).resolve().parents[1]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--store', required=True)
    ap.add_argument('--table', required=True)
    ap.add_argument('--start', required=True)
    ap.add_argument('--start-row', type=int, default=0)
    ap.add_argument('--quiet-recording', required=True)
    ap.add_argument('--release-order', default='all', choices=('all', 'thumb', 'fingers'))
    ap.add_argument('--stand-s', type=float, default=4.0)
    ap.add_argument('--foot-check', action='store_true')
    a = ap.parse_args(argv)
    sys.path.insert(0, str(WT))
    from trimstack import s0_run as S
    from trimstack import release_phase as RP
    cap = {}
    S.run_stage2 = lambda run_dir, report, **k: cap.setdefault('ctx', report['_ctx'])
    args = ['--store', a.store, '--run', '--mode', 'CAND-T', '--cand-route', a.table, '--heading-hold',
            '--start-traj', a.start, '--start-row', str(a.start_row), '--start-xy', '-0.38', '0.02', '--start-yaw-deg', '0',
            '--rack-abort-mm', '0', '--stand-s', str(a.stand_s), '--table-hold-s', '0', '--release', '--release-order', a.release_order,
            '--quiet-recording', a.quiet_recording]
    if a.foot_check:
        args.append('--foot-check')
    S.main(args)
    c = cap['ctx']
    planner, B = c['planner'], c['B']
    q_start = np.asarray(c['q_start'], float)
    q43 = B.sensed43(q_start[:50])
    q43[S.RIGHT_HAND_SL] = c['closed']
    traj = dict(np.load(a.table, allow_pickle=True))
    Z, _hflag, tinfo = S.cand_table_file(traj, q43, model=planner.m, hold_s=0.0)
    lib = json.loads(Path(S.LIBRARY).read_text())['candidates']
    cand = next(x for x in lib if x['id'] == S.CANDIDATE)
    rel = S.release_post_plan(planner, B, c['base_s0'], q43, Z, cand, c['closed'], joint_names=traj.get('joint_names'),
                              t_join=(None if traj.get('t_join') is None else float(traj['t_join'])))
    info = rel['info']
    tl = RP.timeline(stand_s=S.STAND_FIXED_S, table_s=float(tinfo['table_s']), settle_s=RP.SETTLE_MAX_S, open_s=RP.OPEN_S,
                     withdraw_s=info['withdraw_s'], end_s=RP.END_STAND_S)
    order = planner.arm.order
    open_seg = next(sg for sg in rel['segs'] if sg[0] == S.REL_OPEN)
    sens = np.array([S.sensed_from_motor(order, row) for row in np.asarray(open_seg[2], float)])
    fing_speed = float(np.max(np.abs(np.diff(sens[:, 36:43], axis=0))) / 0.01)
    fing_acc = float(np.max(np.abs(np.diff(sens[:, 36:43], 2, axis=0))) / 0.01 ** 2)
    out = dict(timeline=tl, settle_note='no physics: settle shown at its bound SETTLE_MAX_S = %.1f s' % RP.SETTLE_MAX_S,
               table=dict(table_s=tinfo['table_s'], speed_max=tinfo['speed_max'], accel_max=tinfo['accel_max'],
                          row0_diff_rad=tinfo['row0_diff_rad'], joint_names_checked=info['joint_names_checked']),
               withdraw=dict(rows=info['withdraw_rows'], s=info['withdraw_s'], speed_max_rad_s=info['withdraw_speed_max'],
                             accel_max_rad_s2=info['withdraw_accel_max'], limits=info['withdraw_limits'], cut_row=info['cut_row'],
                             cut_table_s=info['cut_table_s'], front_x_at_table_end_m=info['front_x_at_table_end_m'],
                             front_x_at_cut_m=info['front_x_at_cut_m'], into_lead_in_s=info['withdraw_into_lead_in_s']),
               opening=dict(order=a.release_order, fingers=info['fingers'], closed=info['closed_fingers'], target=info['open_target_fingers'],
                            finger_speed_max_rad_s=round(fing_speed, 4), finger_accel_max_rad_s2=round(fing_acc, 3)),
               quiet=dict(thr_pelvis_rad_s=round(S.QUIET_THR['thr_pelvis_rad_s'], 6), thr_leg_rad_s=round(S.QUIET_THR['thr_leg_rad_s'], 6)),
               segments=[dict(name=s_[0], secs=round(float(s_[1]), 4), rows=int(np.atleast_2d(s_[2]).shape[0])) for s_ in rel['segs']])
    print('RELEASE_TIMELINE', json.dumps(out, indent=1, default=float), flush=True)
    return out


if __name__ == '__main__':
    main()
