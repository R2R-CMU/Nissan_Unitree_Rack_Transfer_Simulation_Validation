"""Part visibility from the bracket camera as the part moves toward the mouth. The part keeps its row orientation;
only its x position changes so that the leading end is 0, 50, 100 and 150 mm in front of the mouth plane (x = 0).
Visible = inside the frustum and the first ray hit is the part (within 6 mm). Writes JSON to argv[1]."""
import json, sys
import numpy as np
import mujoco as mj
import geom as G
import rack_fit as R

def true_T():
    T = np.eye(4); T[:3, :3] = G.D.xmat[G.PART_BODY].reshape(3, 3); T[:3, 3] = G.D.xpos[G.PART_BODY]; return T

if __name__ == '__main__':
    C = R.look_at([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12])
    V, _ = R.part_model(); Vs = V[::20]
    lead_loc, _ = R.leading_end_local()
    pa = G.M.jnt_qposadr[G.M.joint('part_S15_free').id]
    out = {}
    for row in [25, 50, 77]:
        G.set_state(row=row)
        base = G.D.qpos[pa:pa + 7].copy()
        out[str(row)] = {}
        for d_mm in (0, 50, 100, 150):
            G.D.qpos[pa:pa + 7] = base
            mj.mj_forward(G.M, G.D)
            lead_x = (true_T()[:3, :3] @ lead_loc + true_T()[:3, 3])[0]
            G.D.qpos[pa] = base[0] + (-d_mm * 1e-3 - lead_x)
            mj.mj_forward(G.M, G.D)
            Tn = true_T(); Vw = (Tn[:3, :3] @ Vs.T).T + Tn[:3, 3]
            Ci = np.linalg.inv(C)
            pc = (Ci[:3, :3] @ Vw.T).T + Ci[:3, 3]
            z = -pc[:, 2]
            u = R.F_PX * pc[:, 0] / z + R.W / 2 - 0.5; v = -R.F_PX * pc[:, 1] / z + R.H / 2 - 0.5
            inf = (z > 0) & (u >= 0) & (u < R.W) & (v >= 0) & (v < R.H)
            vis = 0; gid = np.array([-1], dtype=np.int32)
            for i in np.nonzero(inf)[0]:
                dvec = Vw[i] - C[:3, 3]; dist = np.linalg.norm(dvec)
                dd = mj.mj_ray(G.M, G.D, C[:3, 3].copy(), dvec / dist, None, 1, -1, gid)
                if gid[0] >= 0 and G.M.geom_bodyid[gid[0]] == G.PART_BODY and abs(dd - dist) < 0.006:
                    vis += 1
            out[str(row)][str(d_mm)] = dict(in_frustum=float(inf.mean()), visible=float(vis / len(Vs)))
        G.D.qpos[pa:pa + 7] = base
        mj.mj_forward(G.M, G.D)
    json.dump(out, open(sys.argv[1], 'w'), indent=1, default=float)
    print(out)
