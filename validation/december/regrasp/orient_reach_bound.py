import sys, json, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand_model as H
rng = np.random.default_rng(0)
lo = {j: H.m.jnt_range[H.mujoco.mj_name2id(H.m, H.mujoco.mjtObj.mjOBJ_JOINT, j), 0] for j in H.HAND_J}
hi = {j: H.m.jnt_range[H.mujoco.mj_name2id(H.m, H.mujoco.mjtObj.mjOBJ_JOINT, j), 1] for j in H.HAND_J}
print('joint ranges', {j: (round(lo[j],2), round(hi[j],2)) for j in H.HAND_J})
best = {d: (0., None) for d in H.DIGIT_J}
for _ in range(4000):
    q = {j: rng.uniform(lo[j], hi[j]) for j in H.HAND_J}
    out, _, _ = H.fk(q)
    for dg in H.DIGIT_J:
        p = np.array(out[dg]['p_wrist'])
        n = np.linalg.norm(p) + out[dg]['r']
        if n > best[dg][0]:
            best[dg] = (float(n), [round(float(v),3) for v in p])
print('max pad-centre distance from wrist origin (+pad radius), m:')
for dg, v in best.items(): print(dg, round(v[0],4), v[1])
# library reach for comparison
L = json.load(open('/home/r2r/nissan-dec-runs/libraries/part1.json'))
mx = 0
for c in L['candidates']:
    for k in c['contacts']:
        pw = np.linalg.inv(np.array(c['T_part_hand']))
        pp = pw @ np.r_[k['point_part_m'], 1]
        mx = max(mx, np.linalg.norm(pp[:3]))
print('library max contact distance from wrist (m):', round(mx,4))
# needed offset along +x (wrist x <= -0.010 world; part COM placement x=0.23179035)
for xp in [-0.08, -0.06, -0.05, -0.02, 0.0, 0.02]:
    for w in [0.0, 0.02, 0.04]:
        cx = 0.23179035 - w + xp
        print('part x %+.2f w %2d mm: contact world x %.3f, needed wrist-to-contact x offset %.3f m' % (xp, w*1000, cx, cx+0.010))
