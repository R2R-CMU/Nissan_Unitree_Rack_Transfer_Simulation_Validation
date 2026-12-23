"""Step 1 check: frames and clearance of the recorded route (read only). Prints part-to-rack minimum over the
route and at key samples. Output goes to the scratch dir given as argv[1]."""
import sys, time, json
import numpy as np
import scene as S

sc = S.Scene()
cell = sc.cell
t0 = time.time()
rows = []
for i in range(0, len(sc.t), 5):
    c = cell.clearances(S.BASE, sc.q[i, :7], sc.q[i, 7], sc.W0, sc.F)
    rows.append((i, float(sc.t[i]), c['part_rack'][0] * 1e3, c['arm_rack'][0] * 1e3, c['arm_body'][0] * 1e3,
                 c['part_body'][0] * 1e3))
rows = np.array(rows)
out = sys.argv[1]
np.save(out + '/scene_clear_every5.npy', rows)
k = int(np.argmin(rows[:, 2]))
print('samples', len(sc.t), 'every-5 rows', len(rows), 'seconds', round(time.time() - t0, 1))
print('part_rack min mm %.2f at sample %d t=%.2f s' % (rows[k, 2], rows[k, 0], rows[k, 1]))
print('arm_rack min mm %.1f, arm_body min mm %.1f, part_body min mm %.1f' % (rows[:, 3].min(), rows[:, 4].min(), rows[:, 5].min()))
for i0 in [0, 500, 1000, len(sc.t) - 1]:
    p = sc.part_T(i0)
    print('t=%.2f part origin %s' % (sc.t[i0], np.round(p[:3, 3], 4)))
print('posture from recording:', bool(sc.enc), 'fingers', np.round(sc.F, 3))
