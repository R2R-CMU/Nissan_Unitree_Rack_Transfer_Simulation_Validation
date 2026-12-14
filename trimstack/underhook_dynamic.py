"""Dynamic bench trial of frontier poses (Amendment 2). Simulation only, fixture part2 at d1=0.36 m.
Usage: python -m trimstack.underhook_dynamic PICKED.json RESULTS.json"""
import sys, json, numpy as np, mujoco as mj
from multiprocessing import Pool
import trimstack.regrasp_bench as rb
from scipy.spatial.transform import Rotation as Rot
import trimstack.underhook_static as OF
R = '/home/r2r/nissan_workcell_2026-12-13'
D1 = 0.36

def trial(args):
    rec_in, imp, draw = args
    x = np.array(rec_in['x'])
    F = rb.Fixture(R, 'part2', 'S01', None, 'parts', setback=0.006 - D1, impratio=imp)
    qpos0 = F.d.qpos.copy()
    rng = np.random.default_rng([draw, rec_in['rank'], int(round(1000 * rec_in['xc'])) + 1000, int(round(1000 * rec_in['dy'])) + 1000, rec_in['seed']])
    h = OF.pose_of(x)
    qo = np.clip(x[6:13], F.limits[:, 0], F.limits[:, 1])
    qc = np.clip(OF.closed_pose(qo), F.limits[:, 0], F.limits[:, 1])
    noise_p = rng.uniform(-0.003, 0.003, 3)
    noise_r = rng.uniform(-np.radians(1), np.radians(1), 3)
    h[:3] += noise_p
    h[3:] = np.roll((Rot.from_rotvec(noise_r) * Rot.from_quat(np.roll(h[3:], -1))).as_quat(), 1)
    F.d.qpos[:] = qpos0
    x0 = float(F.part_T()[0, 3])
    tr = rb.Trace(F)
    opp = {}
    def W():
        return np.linalg.inv(F.part_T()) @ F.hand_T()
    pre = h.copy(); pre[0] -= 0.08
    F.d.qpos[:7] = pre; F.d.qpos[F.qi] = qo; mj.mj_forward(F.m, F.d)
    tr.begin('approach')
    rb._segment(F, tr, 1150, pre, h, qo, qo)
    opp['approach'] = tr.opposition()
    tr.begin('grasp')
    rb._segment(F, tr, 520, h, h, qo, qc, grip=True)
    rb._segment(F, tr, 220, h, h, qc, qc, grip=True)
    # Reference set after the closure hold, as in regrasp_bench.run_trial: drift is measured from the
    # closed, settled grip, so the squeeze itself does not count as withdrawal slip.
    tr.ref = W(); tr.cum_ref = W()
    opp['grasp'] = tr.opposition()
    lifted = h.copy(); lifted[2] += 0.005
    tr.begin('lift')
    rb._segment(F, tr, 300, h, lifted, qc, qc, grip=True)
    opp['lift'] = tr.opposition()
    end = lifted.copy(); end[0] -= 0.51
    tr.begin('withdraw')
    rb._segment(F, tr, 5000, lifted, end, qc, qc, grip=True)
    opp['withdraw'] = tr.opposition()
    tr.begin('hold'); tr.hold_ref = W()
    rb._segment(F, tr, 7000, end, end, qc, qc, grip=True, hold=True)
    opp['hold'] = tr.opposition()
    tr.flush()
    dx = x0 - float(F.part_T()[0, 3])
    flags = sorted({f for _, fl in tr.history for f in fl})
    full = bool(dx >= 0.50 and not (set(flags) & {'rack', 'palm', 'floor', 'lost'}))
    return dict(rank=rec_in['rank'], xc=rec_in['xc'], dy=rec_in['dy'], seed=rec_in['seed'], clear_part_mm=rec_in['clear_part_mm'],
                sim_src=rec_in['sim']['src'], impratio=imp, draw=draw, pull_m=round(dx, 3), full_draw=full,
                flags=flags, drift_closure_mm=round(1000 * tr.drift_t, 2), drift_closure_deg=round(np.degrees(tr.drift_r), 2),
                hold_drift_mm=round(1000 * tr.hold_t, 2), hold_drift_deg=round(np.degrees(tr.hold_r), 2),
                hold_screen=bool(1000 * tr.hold_t <= 5 and np.degrees(tr.hold_r) <= 3),
                opposition=opp, rack_hits=tr.rack_hits, floor_hits=tr.floor_hits, lost_stage=tr.lost_stage,
                noise_pos_mm=(1000 * noise_p).round(2).tolist(), noise_rot_deg=np.degrees(noise_r).round(2).tolist())

if __name__ == '__main__':
    picked = json.load(open(sys.argv[1]))
    jobs = [(p, imp, d) for p in picked for imp in (5.0, 50.0) for d in range(4)]
    out = []
    with Pool(6) as pool:
        for r in pool.imap_unordered(trial, jobs):
            out.append(r)
            print(json.dumps({k: r[k] for k in ('rank', 'impratio', 'draw', 'pull_m', 'full_draw', 'flags', 'hold_drift_mm')}), flush=True)
    json.dump(out, open(sys.argv[2], 'w'), default=float, indent=1)
    print('done', len(out))
