"""Stage A: check J^T f_on_part (reconstructed hold contacts, all hand-body contacts) against the
logged finger actuator forces (fingers npz cols 22-28) in the diagS13B scene. No tuning."""
import sys, json
from pathlib import Path
import numpy as np, mujoco as mj
sys.argv += []  # no args
exec(open('/home/r2r/nissan-dev-scratch-amd3/hyp_logs.py').read().split("if __name__ == '__main__':")[0].replace("OUT = sys.argv[1]", "OUT = None"))
F = np.load(LOGD/'diagS13B_fingers.npz')
fing = F['fingers']; act_names = list(F['names_act'])
steps = {}
for r in C[(C[:,0] >= 11.5) & (C[:,0] <= 17.5)]:
    steps.setdefault(round(float(r[0]), 4), []).append(r)
ks = np.array(sorted(fing_k for fing_k in range(len(T))))
rows = []
keys = sorted(steps)[::40]
for t in keys:
    rs = steps[t]
    k = int(np.argmin(np.abs(T - t)))
    d.qpos[:] = Q[k]; d.qvel[:] = 0; mj.mj_forward(m, d)
    # match each logged contact to a live contact to get the normal
    rowsq = []
    for r in rs:
        best = None
        for i in range(d.ncon):
            c = d.contact[i]
            if {int(c.geom[0]), int(c.geom[1])} != {int(r[3]), int(r[4])}: continue
            dd = np.linalg.norm(np.asarray(c.pos) - r[18:21])
            if best is None or dd < best[0]: best = (dd, np.array(c.frame).reshape(3,3))
        if best is None or best[0] > 1e-3: continue
        R = best[1]
        f_on_part = float(r[5])*R[0] + float(r[6])*R[1] + float(r[7])*R[2]  # sign s=+1 (balance-verified)
        hb = int(r[1]); p = r[18:21]
        jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, p, hb)
        rowsq.append((jp.T @ f_on_part))
    if not rowsq: continue
    Qc = np.sum(rowsq, axis=0)
    # finger dofs of the hand joints
    dof = [m.jnt_dofadr[m.joint(n).id] for n in act_names]
    tau_pred = Qc[dof]
    idx = int(np.argmin(np.abs(fing[:,0] - t)))
    tau_meas = fing[idx, 22:29]
    rows.append(dict(t=t, pred=tau_pred.round(4).tolist(), meas=tau_meas.round(4).tolist()))
pred = np.array([r['pred'] for r in rows]); meas = np.array([r['meas'] for r in rows])
out = dict(names=act_names, n=len(rows), rows=rows[:6],
           corr_per_joint=[float(np.corrcoef(pred[:,j], meas[:,j])[0,1]) if np.std(pred[:,j])>0 and np.std(meas[:,j])>0 else None for j in range(7)],
           slope_meas_over_pred=[float(np.sum(pred[:,j]*meas[:,j])/max(np.sum(pred[:,j]**2),1e-12)) for j in range(7)],
           mean_abs_meas=meas.__abs__().mean(axis=0).round(4).tolist(), mean_abs_pred=np.abs(pred).mean(axis=0).round(4).tolist())
print(json.dumps(out, indent=1))
