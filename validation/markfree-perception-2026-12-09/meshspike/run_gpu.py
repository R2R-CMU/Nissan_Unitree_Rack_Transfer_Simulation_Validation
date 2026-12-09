"""MuJoCo Warp engine check (GPU) on the recorded scene and the mesh variants.

Stepping follows warp_cycle.py: mjw.step1 -> joint PD torque kernel -> mjw.step2, captured in a CUDA graph,
1 world, nconmax/njmax = WarpStepper defaults for 15 workpieces (720 / 1920). Robot joints are held by
PD on the recorded frame-0 qpos (gains from onboard_control.py; legs approximated at 330/9).
Each variant gets fresh put_model/put_data for the timing passes and the diagnostic pass.
Timing: 3 interleaved repeats of 500 steps (2.0 s sim) per variant (control included), no host readback.
Diagnostics: one per-step-readback run on a fresh put_data.
Holds the shared GPU lock (/home/r2r/.cache/reel-to-real/onboard-gpu/3) for the whole process.
Usage: run_gpu.py variant [variant ...]     writes results/gpu_<variant>.json
"""
import sys, os, json, time, fcntl
import numpy as np, mujoco, warp as wp, mujoco_warp as mjw
from common import *

HERE = os.path.dirname(os.path.abspath(__file__))
LOCK = '/home/r2r/.cache/reel-to-real/onboard-gpu/3'
REPEATS = 3


@wp.kernel
def hold_torque(qpos: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float),
                bias: wp.array2d(dtype=float), ctrl: wp.array2d(dtype=float),
                qadr: wp.array(dtype=int), dadr: wp.array(dtype=int),
                tgt: wp.array(dtype=float), kp: wp.array(dtype=float), kd: wp.array(dtype=float)):
    i = wp.tid()
    ctrl[0, i] = kp[i] * (tgt[i] - qpos[0, qadr[i]]) - kd[i] * qvel[0, dadr[i]] + bias[0, dadr[i]]


class Harness:
    """One variant: host model, recorded start state, fresh device state and captured graph."""

    def __init__(self, variant, traj):
        self.variant = variant
        self.mesh = variant != 'ctrl_box'
        self.m = mujoco.MjModel.from_xml_path(os.path.join(HERE, 'xml', variant + '.xml'))
        self.q0 = initial_qpos(self.m, traj, mesh_pose=self.mesh)
        self.qadr, self.dadr, kp, kd, _ = actuator_arrays(self.m)
        self.tgt = self.q0[self.qadr].astype(np.float32)
        self.kp, self.kd = kp, kd
        self.j = self.m.joint('part_08_free')
        self.jadr, self.vadr = int(self.j.qposadr[0]), int(self.j.dofadr[0])
        self.part_body = self.m.body('part_08').id
        self.dev = wp.get_device('cuda:0')

    def fresh(self):
        """Build device model/data from the recorded state and capture one control cycle step."""
        d = mujoco.MjData(self.m)
        d.qpos[:] = self.q0
        mujoco.mj_forward(self.m, d)
        with wp.ScopedDevice(self.dev):
            self.mw = mjw.put_model(self.m)
            self.dw = mjw.put_data(self.m, d, nworld=1, nconmax=NCONMAX, njmax=NJMAX)
            self.qa = wp.array(self.qadr, dtype=int); self.da = wp.array(self.dadr, dtype=int)
            self.tg = wp.array(self.tgt, dtype=float)
            self.kpa = wp.array(self.kp, dtype=float); self.kda = wp.array(self.kd, dtype=float)
            t0 = time.perf_counter()
            with wp.ScopedCapture(device=self.dev, force_module_load=False) as cap:
                mjw.step1(self.mw, self.dw)
                wp.launch(hold_torque, dim=self.m.nu,
                          inputs=[self.dw.qpos, self.dw.qvel, self.dw.qfrc_bias, self.dw.ctrl,
                                  self.qa, self.da, self.tg, self.kpa, self.kda])
                mjw.step2(self.mw, self.dw)
            self.graph = cap.graph
            self.capture_s = time.perf_counter() - t0

    def time_run(self):
        for _ in range(10):
            wp.capture_launch(self.graph)
        wp.synchronize()
        t0 = time.perf_counter()
        for _ in range(STEPS):
            wp.capture_launch(self.graph)
        wp.synchronize()
        return time.perf_counter() - t0

    def diagnose(self):
        m, dw = self.m, self.dw
        hist_q = [self.q0.copy()]
        hist_v = []
        ncon, nefc, part_con, pair_last = [], [], [], {}
        nonfinite = False
        with wp.ScopedDevice(self.dev):
            for _ in range(STEPS):
                wp.capture_launch(self.graph)
                wp.synchronize()
                qp = dw.qpos.numpy()[0]; qv = dw.qvel.numpy()[0]
                if not (np.isfinite(qp).all() and np.isfinite(qv).all()):
                    nonfinite = True
                nc = int(dw.nacon.numpy()[0]); ne = int(dw.nefc.numpy()[0])
                ncon.append(nc); nefc.append(ne)
                pc = 0
                if nc:
                    gp = dw.contact.geom.numpy()[:nc]
                    gb = m.geom_bodyid
                    touch = (gb[gp[:, 0]] == self.part_body) | (gb[gp[:, 1]] == self.part_body)
                    pc = int(touch.sum())
                    pair_last = {}
                    for a, b in gp[touch]:
                        other = b if gb[a] == self.part_body else a
                        pn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, int(other)) or f'geom{other}'
                        pair_last[pn] = pair_last.get(pn, 0) + 1
                part_con.append(pc)
                hist_q.append(qp.copy()); hist_v.append(qv.copy())
            overflow = None
            if hasattr(dw, 'overflow'):
                overflow = int(dw.overflow.numpy()[0])
            gxp = dw.geom_xpos.numpy()[0]; gxm = dw.geom_xmat.numpy()[0]
        r = dict(nonfinite_state=bool(nonfinite),
                 max_total_contacts=int(max(ncon)), max_nefc=int(max(nefc)),
                 part_contacts_max=int(max(part_con)),
                 part_contacts_last_0p5s=[int(min(part_con[-HALF:])), int(max(part_con[-HALF:]))],
                 part_contact_geoms_last_sample=pair_last,
                 overflow_flag=overflow,
                 robot_base_z_start_end=[round(float(hist_q[0][2]), 4), round(float(hist_q[-1][2]), 4)])
        Q = np.array(hist_q)
        V = np.array(hist_v)
        r.update(part_metrics(hist_q, hist_v[-1], self.jadr, self.vadr))
        last = slice(-HALF, None)
        pz = Q[:, self.jadr + 2]
        r['part_z_range_last_0p5s_mm'] = round(float((pz[last].max() - pz[last].min()) * 1000), 3)
        r['part_peak_lin_vel_last_0p5s_mps'] = round(float(np.abs(V[last, self.vadr:self.vadr + 3]).max()), 5)
        r['part_peak_ang_vel_last_0p5s_radps'] = round(float(np.abs(V[last, self.vadr + 3:self.vadr + 6]).max()), 5)
        r['time_to_rest_s'], r['peak_lin_vel_after_0p2s_mps'] = rest_time(Q, V, self.jadr, self.vadr)
        if self.mesh:
            zs = []
            for gi in range(m.ngeom):
                if m.geom_bodyid[gi] == self.part_body and m.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH:
                    did = m.geom_dataid[gi]
                    va, vn = m.mesh_vertadr[did], m.mesh_vertnum[did]
                    W = gxp[gi] + (gxm[gi].reshape(3, 3) @ m.mesh_vert[va:va + vn].T).T
                    zs.append(W[:, 2].min())
            low = float(min(zs))
            r['part_lowest_z_end_m'] = round(low, 5)
            r['part_lowest_vertex_minus_shelf_top_mm'] = round((low - SHELF_TOP) * 1000, 2)
        return r


def control_summary(variant, timing):
    return dict(variant=variant, steps_per_s_runs=[round(STEPS / t, 1) for t in timing])


def main():
    names = sys.argv[1:]
    traj = np.load(TRAJ)
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    lockf = open(LOCK, 'a+')
    while True:
        try:
            fcntl.flock(lockf, fcntl.LOCK_EX | fcntl.LOCK_NB)
            break
        except BlockingIOError:
            print('GPU lock held; waiting 30 s', flush=True)
            time.sleep(30)
    print('GPU lock acquired', flush=True)
    harn = {}
    with wp.ScopedDevice(wp.get_device('cuda:0')):
        for v in names:
            harn[v] = Harness(v, traj)
    timing = {v: [] for v in names}
    for rep in range(REPEATS):
        for v in names:  # interleaved so control and variants see the same GPU load
            h = harn[v]
            h.fresh()
            timing[v].append(h.time_run())
            print(f'timing rep {rep} {v}: {STEPS / timing[v][-1]:.1f} steps/s', flush=True)
    for v in names:
        h = harn[v]
        h.fresh()
        r = dict(variant=v, nq=h.m.nq, nv=h.m.nv, nu=h.m.nu, ngeom=h.m.ngeom,
                 nconmax=NCONMAX, njmax=NJMAX, put_model='OK', capture_s=round(h.capture_s, 2),
                 steps=STEPS, dt=DT, sim_s=SIM_SECONDS)
        r['steps_per_s_runs'] = [round(STEPS / t, 1) for t in timing[v]]
        r['steps_per_s_median'] = round(float(np.median(r['steps_per_s_runs'])), 1)
        r.update(h.diagnose())
        with open(os.path.join(HERE, 'results', f'gpu_{v}.json'), 'w') as f:
            json.dump(r, f, indent=1)
        print(json.dumps(r), flush=True)
    fcntl.flock(lockf, fcntl.LOCK_UN)


if __name__ == '__main__':
    main()
