"""Stepped-closure under-grasp frontier. DE cost is static (margin-inflated fixture, 5 mm part, 10 mm rack);
finalists (top-40 distinct members of the final DE population per job) are checked on the exact fixture
by stepped PD closure, trace flags, HandAudit-style acceptance and the per-digit LP (sim and spec friction)."""
"""Stepped-closure under-grasp frontier (simulation only). Usage: python -m trimstack.underhook_frontier OUT.jsonl"""
import json, sys, numpy as np, mujoco as mj
from multiprocessing import Pool
from scipy.optimize import differential_evolution
import trimstack.regrasp_bench as rb
import trimstack.underhook_check as U
import trimstack.underhook_static as OF
from trimstack.wrench_lp import LPError
MIN_PART, MIN_RACK = 0.005, 0.010
R = '/home/r2r/nissan_workcell_2026-12-13'

def setup_cost():
    F = rb.pulled_fixture(R, 'part2', 'S01', 0.36)
    F.m.geom_margin[:] = 0.0
    F.m.geom_margin[(F.groups >= 1) & (F.groups <= 5)] = MIN_PART
    F.m.geom_margin[F.groups == 0] = MIN_RACK       # rack margin raised to the 10 mm penalty threshold
    mj.mj_forward(F.m, F.d)
    rt, rf = 1000 * F.m.geom_size[F.curr[:2], 0]
    v = F.verts @ F.part_T()[:3, :3].T + F.part_T()[:3, 3]
    return F, rt / 1000, rf / 1000, v

def setup_exact():
    F = rb.pulled_fixture(R, 'part2', 'S01', 0.36)   # engine margins untouched
    mj.mj_forward(F.m, F.d)
    return F

def finalist(F, x, qpos0):
    """Exact checks for one population member. Returns a dict."""
    h = OF.pose_of(x)
    qo = np.clip(x[6:13], F.limits[:, 0], F.limits[:, 1])
    qc = np.clip(OF.closed_pose(qo), F.limits[:, 0], F.limits[:, 1])
    F.d.qpos[:] = qpos0
    F.update(h, qo)
    cl = U.clearance_from_collision(F)
    rec = dict(clear_part_mm=cl['part_mm'], clear_rack_mm=cl['rack_mm'])
    if not cl['ok']:
        rec['stage'] = 'clearance'
        return rec
    F.d.qpos[:] = qpos0
    tr, _ = U.step_grasp(F, h, qo, qc=qc)
    rec['trace_bad'] = sorted(tr.bad) + [k for _, f in tr.history for k in f]
    rec['trace_bad'] = sorted(set(rec['trace_bad']))
    rec['opposition'] = round(tr.opposition(), 3)
    cts = U.settled_contacts(F)
    aud = U.audit(F, cts)
    rec['audit'] = aud
    if not (aud['opposed'] and aud['clean']) or rec['trace_bad']:
        rec['stage'] = 'rejected'
        return rec
    wr, _ = U.wrench_from_contacts(F, cts, U.FRICTION['sim'])
    rec['digits'] = sorted(c['digit'] for c in wr)
    for fr in ('sim', 'spec'):
        wr, _ = U.wrench_from_contacts(F, cts, U.FRICTION[fr])
        rec[fr] = U.load_multiples(F, wr) if wr else None
    rec['stage'] = 'closed'
    return rec

def job(args):
    xc, dy, seed = args
    F, rt, rf, v = setup_cost()
    tt, tu = OF.targets(v, rt, rf, xc, dy)
    zmid = float(np.mean(v[:, 2]))
    cost = OF.make_cost(F, tt, tu)
    lo = np.r_[xc - 0.12, dy - 0.10, zmid - 0.12, [-np.pi] * 3, F.limits[:, 0]]
    hi = np.r_[xc + 0.12, dy + 0.10, zmid + 0.12, [np.pi] * 3, F.limits[:, 1]]
    seeds = OF.seeds_for(F, cost, lo, hi, tt, tu, zmid, xc, dy)
    rng = np.random.default_rng(seed)
    pop = []
    for s_ in seeds:
        pop.append(s_)
        for _ in range(12):
            pert = s_ + rng.normal(0, 1, s_.size) * np.r_[[0.01] * 3, [0.1] * 3, [0.1] * 7]
            pop.append(np.clip(pert, lo, hi))
    init = np.array(pop[:195])
    res = differential_evolution(cost, list(zip(lo, hi)), maxiter=300, popsize=15, init=init, seed=seed,
                                 polish=False, tol=0, mutation=(0.5, 1.0), recombination=0.7)
    # top-40 distinct members of the final population (by static cost)
    order = np.argsort(res.population_energies)
    chosen, seen = [], set()
    for k in order:
        key = tuple(np.round(res.population[k], 4))
        if key in seen:
            continue
        seen.add(key)
        chosen.append((int(k), res.population[k]))
        if len(chosen) == 40:
            break
    Fx = setup_exact()
    qpos0 = Fx.d.qpos.copy()
    out = []
    for i, (k, x) in enumerate(chosen):
        try:
            r = finalist(Fx, x, qpos0)
        except LPError as exc:
            r = dict(stage='lp_error', error=str(exc)[:200])
        r.update(xc=xc, dy=dy, seed=seed, rank=i, static_cost=float(res.population_energies[k]), x=[float(v) for v in x])
        out.append(r)
    return out

if __name__ == '__main__':
    OUT = sys.argv[1]
    jobs = [(xc, dy, seed) for xc in (-0.15, -0.20, -0.25, -0.30) for dy in (-0.02, 0.02) for seed in (113, 783, 1205, 44, 807)]
    with Pool(6) as p, open(OUT, 'w') as f:
        for batch in p.imap_unordered(job, jobs):
            for r in batch:
                f.write(json.dumps(r, default=float) + '\n')
            f.flush()
    print('done', len(jobs))
