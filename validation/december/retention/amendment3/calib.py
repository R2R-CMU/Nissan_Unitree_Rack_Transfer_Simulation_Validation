"""Corrected calibration on ONE scene model (diagS13B, run candidate part1-83-66784-c80).
Geometric check, pad-only Stage A, Stage B statics with library geometry at the actual part pose.
All Jacobians and poses come from the scene model `hl.m` / `hl.d`, passed explicitly."""
import sys, json, importlib.util
sys.path.insert(0, "/home/r2r/nissan-dev-scratch-amd3")
from pathlib import Path
import numpy as np, mujoco as mj
sys.argv = ['x', '/dev/null']
spec = importlib.util.spec_from_file_location('hl', '/home/r2r/nissan-dev-scratch-amd3/hyp_logs.py')
hl = importlib.util.module_from_spec(spec); spec.loader.exec_module(hl)
m, d = hl.m, hl.d
PART = hl.m.body('part_S13').id; HAND = m.body('right_wrist_yaw_link').id
FREE = m.joint('part_S13_free').qposadr[0]
LIB = json.loads(Path('/home/r2r/nissan-dec-runs/libraries/part1.json').read_text())
CAND = [c for c in LIB['candidates'] if c['id'] == 'part1-83-66784-c80'][0]
FING_J = [m.joint(i).name for i in range(m.njnt) if m.joint(i).name.startswith('right_hand_')]
PADBODY = {'thumb': 'right_hand_thumb_2_link', 'index': 'right_hand_index_1_link', 'middle': 'right_hand_middle_1_link'}
PADGEOM = {'pad_thumb': 'thumb', 'pad_index': 'index', 'pad_middle': 'middle'}
FD = np.load(hl.LOGD/'diagS13B_fingers.npz'); fing = FD['fingers']
jn_names = list(FD['names_joint']); an_names = list(FD['names_act'])
C = hl.C
MASS = 0.135; GVEC = np.array([0, 0, -9.81])

def frame_at(t):
    k = int(np.argmin(np.abs(hl.T - t)))
    d.qpos[:] = hl.Q[k]; d.qvel[:] = 0; mj.mj_forward(m, d)
    return k

def pose(body):
    return d.xpos[body].copy(), d.xmat[body].reshape(3,3).copy()

def pad_contacts(t, tol=0.0005):
    """Logged pad-geom contacts at time t, with live normals at that frame."""
    rows = C[np.abs(C[:,0] - t) < 1e-6]
    out = []
    for r in rows:
        g = m.geom(int(r[3])).name or ''
        if g not in PADGEOM: continue
        best = None
        for i in range(d.ncon):
            c = d.contact[i]
            if {int(c.geom[0]), int(c.geom[1])} != {int(r[3]), int(r[4])}: continue
            dd = np.linalg.norm(np.asarray(c.pos) - r[18:21])
            if best is None or dd < best[0]: best = (dd, c)
        if best is None or best[0] > tol: continue
        R = np.array(best[1].frame).reshape(3,3)
        fw = float(r[5])*R[0] + float(r[6])*R[1] + float(r[7])*R[2]
        out.append(dict(digit=PADGEOM[g], p=np.array(r[18:21]), n=R[0].copy(), fw=fw, hb=int(r[1]), Fn=float(r[5]), Ft=np.array([r[6], r[7]])))
    return out

def library_in_part():
    T = np.asarray(CAND['T_part_hand'], float); Ti = np.linalg.inv(T)
    return {ct['digit']: dict(p=np.array(ct['point_part_m']), n=np.array(ct['normal_part'])/np.linalg.norm(ct['normal_part'])) for ct in CAND['contacts']}

def geom_check(t):
    k = frame_at(t)
    xp, Rp = pose(PART)
    lib = library_in_part()
    rows = []
    for pc in pad_contacts(t):
        pp = Rp.T @ (pc['p'] - xp)                       # measured point in the part frame
        np_ = Rp.T @ pc['n']
        com_p = Rp.T @ (d.xipos[PART] - xp)
        if np.dot(np_, com_p - pp) < 0: np_ = -np_          # orient into the part (library convention)
        L = lib[pc['digit']]
        ang = float(np.degrees(np.arccos(np.clip(np.dot(np_, L['n']), -1, 1))))
        rows.append(dict(digit=pc['digit'], dist_mm=round(float(1000*np.linalg.norm(pp - L['p'])),2),
                         normal_angle_deg=round(ang,2), meas_point_part_m=pp.round(4).tolist(), lib_point_part_m=L['p'].round(4).tolist()))
    return dict(t=round(float(t),3), rows=rows)

def stageA(tlo, tlat, pads_only, step=40):
    """Joint torque from reconstructed hold contacts vs measured actuator forces."""
    out = []
    for t in np.unique(np.round(C[(C[:,0]>=tlo)&(C[:,0]<=tlat), 0], 4))[::step]:
        k = frame_at(t)
        Rows = C[np.abs(C[:,0]-t)<1e-6]
        tau_pred = np.zeros(m.nv)
        for r in Rows:
            g = m.geom(int(r[3])).name or ''
            if pads_only and not g.startswith('pad_'): continue
            best=None
            for i in range(d.ncon):
                c = d.contact[i]
                if {int(c.geom[0]), int(c.geom[1])} != {int(r[3]), int(r[4])}: continue
                dd = np.linalg.norm(np.asarray(c.pos)-r[18:21])
                if best is None or dd<best[0]: best=(dd,c)
            if best is None or best[0]>1e-3: continue
            R = np.array(best[1].frame).reshape(3,3)
            fw = float(r[5])*R[0]+float(r[6])*R[1]+float(r[7])*R[2]
            jp = np.zeros((3,m.nv)); mj.mj_jac(m, d, jp, None, r[18:21], int(r[1]))
            tau_pred += jp.T @ fw
        dof = [m.jnt_dofadr[m.joint(n).id] for n in an_names]
        idx = int(np.argmin(np.abs(fing[:,0]-t)))
        out.append((tau_pred[dof], fing[idx,22:29]))
    P = np.array([o[0] for o in out]); Mm = np.array([o[1] for o in out])
    return dict(n=len(out), joint=an_names,
                pred_mean=P.mean(0).round(4).tolist(), meas_mean=Mm.mean(0).round(4).tolist(),
                slope=[round(float(np.sum(P[:,j]*Mm[:,j])/max(np.sum(P[:,j]**2),1e-12)),3) for j in range(7)],
                corr=[round(float(np.corrcoef(P[:,j],Mm[:,j])[0,1]),4) for j in range(7)],
                pad_share_of_meas=[round(float(np.mean(P[:,j])/np.mean(Mm[:,j])),3) if abs(np.mean(Mm[:,j]))>1e-6 else None for j in range(7)])

def _main_a():
    res = {}
    res['geom_check_t11.0'] = geom_check(11.0)
    res['geom_check_t14.0'] = geom_check(14.0)
    res['geom_check_t17.0'] = geom_check(17.0)
    res['stageA_pads_only_hold'] = stageA(11.0, 17.5, pads_only=True)
    res['stageA_all_contacts_hold'] = stageA(11.0, 17.5, pads_only=False)
    print(json.dumps(res, indent=1))
    Path('/home/r2r/nissan-dev-scratch-amd3/calib_part1.json').write_text(json.dumps(res, indent=1))

def stageB(t):
    """Statics at the actual pose: library points/normals mapped by the measured part and wrist poses."""
    k = frame_at(t)
    xp, Rp = pose(PART); xh, Rh = pose(HAND)
    lib = library_in_part()
    pts = []
    for dg, L in lib.items():
        pw = xp + Rp @ L['p']; nw = Rp @ L['n']
        ph = Rh.T @ (pw - xh); nh = Rh.T @ nw
        pts.append(dict(digit=dg, p=ph, n=nh, body=PADBODY[dg]))
    dofs = {dg: [m.jnt_dofadr[m.joint(n).id] for n in an_names] for dg in ['x']}
    qmeas = dict(zip(jn_names, None or []))
    idx = int(np.argmin(np.abs(fing[:,0]-t)))
    tau = dict(zip(an_names, fing[idx,22:29]))
    # joint Jacobians at the measured posture (scene model) in the hand frame
    rows = []; rhs = []; N = len(pts); nx = 3*N
    jn_all = an_names
    for jn in jn_all:
        row = np.zeros(nx); dof = m.jnt_dofadr[m.joint(jn).id]
        for kk, p in enumerate(pts):
            jp = np.zeros((3,m.nv)); mj.mj_jac(m, d, jp, None, xh + Rh @ p['p'], m.body(p['body']).id)
            row[3*kk:3*kk+3] = (Rh.T @ jp)[:, dof]
        rows.append(row); rhs.append(tau[jn])
    Wg = -MASS*(Rh.T @ GVEC)
    com_h = Rh.T @ (d.xipos[PART] - xh)
    for i in range(3):
        row = np.zeros(nx)
        for kk in range(N): row[3*kk+i] = 1.0
        rows.append(row); rhs.append(Wg[i])
    for i in range(3):
        row = np.zeros(nx)
        for kk, p in enumerate(pts):
            rr = p['p'] - com_h; Sk = np.array([[0,-rr[2],rr[1]],[rr[2],0,-rr[0]],[-rr[1],rr[0],0]])
            row[3*kk:3*kk+3] = Sk[i]
        rows.append(row); rhs.append(0.)
    A = np.array(rows); b = np.array(rhs)
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = float(np.linalg.norm(A@x-b))
    # measured pad forces at t (hand frame), from the logged pad contacts at this exact step
    meas = {}
    for pc in pad_contacts(t):
        meas.setdefault(pc['digit'], []).append(pc)
    out = []
    for kk, p in enumerate(pts):
        f = x[3*kk:3*kk+3]; Fn = float(f@p['n']); tt = f - Fn*p['n']
        rec = dict(digit=p['digit'], model_Fn=round(Fn,3), model_Ft=round(float(np.linalg.norm(tt)),3),
                   model_ratio=round(float(np.linalg.norm(tt)/max(abs(Fn),1e-9)),3))
        if p['digit'] in meas:
            pc = meas[p['digit']][0]
            fm = Rh.T @ pc['fw']; nm = Rh.T @ pc['n']
            Fm = float(fm@nm); tm = fm - Fm*nm
            rec.update(meas_Fn=round(Fm,3), meas_Ft=round(float(np.linalg.norm(tm)),3), meas_ratio=round(float(np.linalg.norm(tm)/max(abs(Fm),1e-9)),3))
        out.append(rec)
    return dict(t=round(float(t),3), resid=round(res,4), rank=int(np.linalg.matrix_rank(A,tol=1e-9)), n=A.shape[1], pads=out)

def stageC(t):
    """Predicted joint torque from the compliant model vs measured actuator forces and stall posture."""
    import compliant_model as cm
    res = cm.solve(CAND, mode='predicted', gravity=False, wrist_R=np.eye(3))
    idx = int(np.argmin(np.abs(fing[:,0]-t)))
    meas_tau = dict(zip(an_names, fing[idx,22:29].round(4).tolist()))
    meas_q = dict(zip(jn_names, fing[idx,1:8].round(4).tolist()))
    return dict(t=round(float(t),3), touch={k: round(v,4) for k,v in res['touch'].items()},
                overtravel={k: round(v,4) for k,v in res['overtravel'].items()},
                pred_tau={k: round(v,4) for k,v in res['tau_pred'].items()},
                pred_dq={k: round(v,4) for k,v in res['dq'].items()},
                meas_tau={str(k): v for k,v in meas_tau.items()}, meas_q={str(k): v for k,v in meas_q.items()},
                meas_dq_vs_touch={str(k): round(meas_q[str(k)] - res['touch'][str(k)],4) for k in res['touch']})

if __name__ == '__main__':
    res = json.loads(Path('/home/r2r/nissan-dev-scratch-amd3/calib_part1.json').read_text())
    res['stageB_t11.5'] = stageB(11.5)
    res['stageB_t14.0'] = stageB(14.0)
    res['stageC_t11.5'] = stageC(11.5)
    print(json.dumps({k: res[k] for k in ['stageB_t11.5','stageB_t14.0','stageC_t11.5']}, indent=1, default=str))
    Path('/home/r2r/nissan-dev-scratch-amd3/calib_part1.json').write_text(json.dumps(res, indent=1, default=str))
