"""Plant reference for the pass criterion, per family, over the recorded orders (the same runs and orders as
plant_slip.py, first 6 runs; one process per run). Per order, from the recorded trajectory:
  slip_end / rot_end: part in the wrist frame, close end -> extract end (plant_slip.py definition);
  lift: max rise of the part above its height at the first right-hand contact, to the extract end (onboard_score's
        `lift` definition, cut at the extract end = the rig's carry window);
  dropped: floor contact, or the part below its close-end height by 30 mm, within the window.
Also the scorer's own lift_m and accepted flag from onboard-score.json, for reference.
Output: out/plant_table.json, {family: [[slip_mm, rot_deg, lift_mm, dropped, accepted, scorer_lift_mm], ...]}."""
import glob, json, collections, multiprocessing as mp, numpy as np, mujoco

ROOT = '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
OUT = '/home/r2r/.local/share/r2r-grasp-lib/generator/out/plant_table.json'


def ang(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def do_run(run):
    m = mujoco.MjModel.from_xml_path(run + '/scene.xml')
    d = mujoco.MjData(m)
    tr = np.load(run + '/trajectory.npz', allow_pickle=True)
    S = json.load(open(run + '/onboard-score.json'))['by_order']
    W = m.body('right_wrist_yaw_link').id
    hand_g = np.array([m.body(b).name.startswith('right_hand_') for b in m.geom_bodyid])
    floor = m.geom('floor').id
    out = collections.defaultdict(list)
    for k, o in enumerate(S):
        w = np.where(tr['order_index'] == k)[0]
        ph = tr['phase'][w]
        c = w[ph == 'close']; e = w[ph == 'extract']
        if not len(c) or not len(e):
            continue
        ap = tr['active_part'][w[0]]
        part = ap if str(ap).startswith('part_') else f'part_{int(ap) + 1:02d}'
        P = m.body(part).id
        part_g = m.geom_bodyid == P

        def pose(i):
            d.qpos[:] = tr['qpos'][i]
            mujoco.mj_kinematics(m, d)
            return d.xpos[P].copy(), d.xmat[P].reshape(3, 3).copy(), d.xpos[W].copy(), d.xmat[W].reshape(3, 3).copy()

        def rel(i):
            pp, Rp, pw, Rw = pose(i)
            return Rw.T @ (pp - pw), Rw.T @ Rp

        a = rel(c[-1]); b = rel(e[-1])
        slip = float(np.linalg.norm(b[0] - a[0]) * 1000)
        rot = ang(a[1].T @ b[1])
        # window: first tick of the order .. extract end
        touch_z = None; lift = 0.; floor_hit = False; z_close = None; z_min = np.inf
        for i in range(w[0], e[-1] + 1):
            d.qpos[:] = tr['qpos'][i]
            mujoco.mj_kinematics(m, d)
            mujoco.mj_collision(m, d)
            z = d.xpos[P][2]
            for ci in range(d.ncon):
                ct = d.contact[ci]
                if ct.dist > .0005:
                    continue
                g1, g2 = ct.geom1, ct.geom2
                if (part_g[g1] and hand_g[g2]) or (part_g[g2] and hand_g[g1]):
                    if touch_z is None:
                        touch_z = z
                if (g1 == floor and part_g[g2]) or (g2 == floor and part_g[g1]):
                    floor_hit = True
            if touch_z is not None:
                lift = max(lift, z - touch_z)
            if i == c[-1]:
                z_close = z
            if z_close is not None and i >= c[-1]:
                z_min = min(z_min, z)
        dropped = bool(floor_hit or (z_close is not None and z_min < z_close - .03))
        out[o['family'][:9]].append((slip, rot, lift * 1000, dropped, bool(o['accepted']), o['lift_m'] * 1000))
    return dict(out)


if __name__ == '__main__':
    runs = sorted(glob.glob(ROOT + '/stock-posture3-gh-*-head-wrist-rgbd-shipment'))[:6]
    out = collections.defaultdict(list)
    with mp.get_context('fork').Pool(len(runs)) as pool:
        for res in pool.map(do_run, runs, chunksize=1):
            for f, v in res.items():
                out[f] += v
    for f, v in out.items():
        v = np.array(v, float)
        print(f"{f:10s} n={len(v)} slip median {np.median(v[:,0]):.1f} p90 {np.percentile(v[:,0],90):.1f} | "
              f"rot median {np.median(v[:,1]):.1f} p90 {np.percentile(v[:,1],90):.1f} | "
              f"window lift median {np.median(v[:,2]):.1f} min {v[:,2].min():.1f} p10 {np.percentile(v[:,2],10):.1f} "
              f"share>=20 {np.mean(v[:,2] >= 20):.2f} | dropped {int(v[:,3].sum())} | "
              f"scorer lift_m median {np.median(v[:,5]):.1f} | accepted {int(v[:,4].sum())}", flush=True)
    json.dump({f: [list(map(float, x)) for x in v] for f, v in out.items()}, open(OUT, 'w'))
    print('wrote', OUT)
