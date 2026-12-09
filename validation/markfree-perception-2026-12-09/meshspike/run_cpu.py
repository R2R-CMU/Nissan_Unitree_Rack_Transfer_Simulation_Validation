"""CPU MuJoCo comparison: same variants, same recorded start state, same joint-hold PD law, host mj_step.
Usage: run_cpu.py variant [variant ...]    writes results/cpu_<variant>.json
"""
import sys, os, json, time
import numpy as np, mujoco
from common import *

HERE = os.path.dirname(os.path.abspath(__file__))


def run(variant, traj):
    mesh = variant != 'ctrl_box'
    m = mujoco.MjModel.from_xml_path(os.path.join(HERE, 'xml', variant + '.xml'))
    d = mujoco.MjData(m)
    q0 = initial_qpos(m, traj, mesh_pose=mesh)
    d.qpos[:] = q0
    qadr, dadr, kp, kd, _ = actuator_arrays(m)
    tgt = q0[qadr]
    j = m.joint('part_08_free'); jadr, vadr = int(j.qposadr[0]), int(j.dofadr[0])
    part_body = m.body('part_08').id
    mujoco.mj_forward(m, d)
    Q = [d.qpos.copy()]; V = []; ncon = []; part_con = []
    t0 = time.perf_counter()
    for _ in range(STEPS):
        mujoco.mj_forward(m, d)
        d.ctrl[:] = kp * (tgt - d.qpos[qadr]) - kd * d.qvel[dadr] + d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)
        Q.append(d.qpos.copy()); V.append(d.qvel.copy())
        nc = d.ncon; ncon.append(nc)
        pc = 0
        for k in range(nc):
            c = d.contact[k]
            if m.geom_bodyid[c.geom1] == part_body or m.geom_bodyid[c.geom2] == part_body:
                pc += 1
        part_con.append(pc)
    el = time.perf_counter() - t0
    Q = np.array(Q); V = np.array(V)
    r = dict(variant=variant, cpu_steps_per_s=round(STEPS / el, 1), max_total_contacts=int(max(ncon)),
             part_contacts_max=int(max(part_con)), part_contacts_last_0p5s=[int(min(part_con[-HALF:])), int(max(part_con[-HALF:]))],
             nonfinite_state=bool(not (np.isfinite(Q).all() and np.isfinite(V).all())),
             robot_base_z_start_end=[round(float(Q[0, 2]), 4), round(float(Q[-1, 2]), 4)])
    hist = [q for q in Q]
    r.update(part_metrics(hist, V[-1], jadr, vadr))
    last = slice(-HALF, None)
    pz = Q[:, jadr + 2]
    r['part_z_range_last_0p5s_mm'] = round(float((pz[last].max() - pz[last].min()) * 1000), 3)
    r['part_peak_lin_vel_last_0p5s_mps'] = round(float(np.abs(V[last, vadr:vadr + 3]).max()), 5)
    r['part_peak_ang_vel_last_0p5s_radps'] = round(float(np.abs(V[last, vadr + 3:vadr + 6]).max()), 5)
    r['time_to_rest_s'], r['peak_lin_vel_after_0p2s_mps'] = rest_time(Q, V, jadr, vadr)
    if mesh:
        mujoco.mj_forward(m, d)
        zs = []
        for gi in range(m.ngeom):
            if m.geom_bodyid[gi] == part_body and m.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH:
                did = m.geom_dataid[gi]; va, vn = m.mesh_vertadr[did], m.mesh_vertnum[did]
                W = d.geom_xpos[gi] + (d.geom_xmat[gi].reshape(3, 3) @ m.mesh_vert[va:va + vn].T).T
                zs.append(W[:, 2].min())
        r['part_lowest_z_end_m'] = round(float(min(zs)), 5)
        r['part_lowest_vertex_minus_shelf_top_mm'] = round((float(min(zs)) - SHELF_TOP) * 1000, 2)
    return r


def main():
    names = sys.argv[1:]
    traj = np.load(TRAJ)
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    for v in names:
        r = run(v, traj)
        json.dump(r, open(os.path.join(HERE, 'results', f'cpu_{v}.json'), 'w'), indent=1)
        print(json.dumps(r), flush=True)


if __name__ == '__main__':
    main()
