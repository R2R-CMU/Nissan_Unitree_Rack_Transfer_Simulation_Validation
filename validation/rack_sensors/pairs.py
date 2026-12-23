"""Crossed pairs of bracket cameras (shared part unknown; each camera's own pose unknown). Rows 60,70,78.
Pairs drawn from bracket candidates with conservative clearance >= 30 mm (pre-registered limit)."""
import json, sys, itertools
import numpy as np
import geom as G
from search import clearance_rows
cands = [([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12]), ([-0.3, -0.6, 1.55], [0.25, -0.60, 1.12]),
         ([-0.3, -0.95, 1.55], [0.25, -0.60, 1.12]), ([-0.3, -0.95, 1.42], [0.25, -0.60, 1.12]),
         ([-0.3, -0.95, 1.2], [0.25, -0.60, 1.12])]
ok = []
for pos, aim in cands:
    clr = clearance_rows(np.array(pos, float), range(len(G.PATH)))
    if clr >= 0.030:
        ok.append((pos, aim, clr))
print('cameras passing 30 mm clearance:', [(p, round(c * 1e3)) for p, a, c in ok], flush=True)
rows = [60, 70, 78]
res = {}
for (pa, aa, _), (pb, ab, _) in itertools.combinations(ok, 2):
    worst = dict(e=0, y=0, yaw=0); per = {}
    for r in rows:
        G.set_state(row=r)
        Ca = G.camera_pose('bracket', pa, aa); Cb = G.camera_pose('bracket', pb, ab)
        cams = [(Ca, G.sample_points(Ca)), (Cb, G.sample_points(Cb))]
        I = G.fisher_multi(cams)
        cov, rank = G.cov_from_info(I, list(range(I.shape[0])))
        if rank < I.shape[0]:
            per[r] = 'not observable (rank %d of %d)' % (rank, I.shape[0]); worst = None; break
        import evaluate as E
        s = G.rel_part_sigmas(E.to_centre(cov[:6, :6], G.part_centre()) + G.bias_cov())
        per[r] = dict(y=round(1.96 * s['y'] * 1e3, 2), e=round(1.96 * s['e_part'] * 1e3, 2), yaw=round(1.96 * s['rz'] * 57.2958, 3))
        worst['e'] = max(worst['e'], per[r]['e']); worst['y'] = max(worst['y'], per[r]['y']); worst['yaw'] = max(worst['yaw'], per[r]['yaw'])
    res[str((pa, pb))] = dict(worst=worst, per_row=per)
    print(pa, pb, worst, flush=True)
json.dump(res, open(sys.argv[1], 'w'), indent=1, default=float)
