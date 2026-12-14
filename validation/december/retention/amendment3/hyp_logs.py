"""Task 1: internal vs gravity tangential load per pad, S13 instrumented release run (diagS13B).
Normals are not in the contact log. They are recovered by re-running collision (mj_forward, no
dynamics) at the logged 25 Hz trajectory frames and matching each logged contact by geom pair + position.
Read-only on the archive. Outputs JSON to argv[1]."""
import sys, json
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.optimize import linprog

LOGD = Path('/home/r2r/.claude/jobs/8bea872a/tmp/dec/retention')
OUT = sys.argv[1]
RUNS = Path('/home/r2r/nissan-dev-pnwhmp98')
def load_run(tag):
    src = RUNS/tag
    mm = mj.MjModel.from_xml_string((src/'scene.xml').read_text().replace('meshdir="."', 'meshdir="/home/r2r/nissan_workcell_2026-12-13"'))
    tr = np.load(src/'trajectory.npz')
    return mm, tr['qpos'], tr['time']
m, Q, T = load_run('diagS13B')
d = mj.MjData(m)
C = np.load(LOGD/'diagS13B_contacts.npz')['contacts']
C2 = np.load(LOGD/'diagS13impr50_contacts.npz')['contacts']
PART = m.body('part_S13').id
MASS = float(m.body_mass[PART]); G_ACC = np.array([0, 0, -9.81])
FREE = m.joint('part_S13_free').qposadr[0]

def frames(Carr, tlo, thi):
    fr = {}
    for k in range(len(T)):
        if T[k] < tlo - .05 or T[k] > thi + .05: continue
        d.qpos[:] = Q[k]; d.qvel[:] = 0; mj.mj_forward(m, d)
        rows = []
        for i in range(d.ncon):
            c = d.contact[i]
            rows.append((int(c.geom[0]), int(c.geom[1]), np.array(c.pos), np.array(c.frame).reshape(3, 3)))
        fr[k] = dict(t=float(T[k]), rows=rows, com=d.xipos[PART].copy(), part_pos=d.qpos[FREE:FREE+3].copy())
    return fr

def match(Carr, fr, tlo, thi):
    sel = Carr[(Carr[:, 0] >= tlo) & (Carr[:, 0] <= thi)]
    ks = np.array(sorted(fr)); kt = np.array([fr[k]['t'] for k in ks])
    out = []
    for r in sel:
        k = ks[np.argmin(np.abs(kt - r[0]))]
        best = None
        for (g1, g2, p, R) in fr[k]['rows']:
            if {g1, g2} != {int(r[3]), int(r[4])}: continue
            dd = np.linalg.norm(p - r[18:21])
            if best is None or dd < best[0]: best = (dd, R, p)
        if best is None:
            out.append(None); continue
        hgn = m.geom(int(r[3])).name or ('body:' + m.body(int(r[1])).name)
        out.append(dict(t=r[0], pad=hgn,
                        k=int(k), R=best[1], pos=r[18:21], dpos=best[0], Fn=r[5], Ft1=r[6], Ft2=r[7], Tor=r[8],
                        slip=np.array([r[13], r[14]]), mu=r[9]))
    return out

def Rj_t1(x): return x['R'][1]
def Rj_t2(x): return x['R'][2]

def run(Carr, tlo, thi, tag):
    fr = frames(Carr, tlo, thi)
    M = match(Carr, fr, tlo, thi)
    ok = [x for x in M if x is not None]
    miss = sum(1 for x in M if x is None)
    dpos = np.array([x['dpos'] for x in ok])
    # sign convention: choose s so that summed contact force on the part supports the weight
    steps = {}
    for x in ok: steps.setdefault(round(x['t'], 4), []).append(x)
    f_world = lambda x, s: s * (x['Fn']*x['R'][0] + x['Ft1']*x['R'][1] + x['Ft2']*x['R'][2])
    tot = []
    for t, xs in steps.items():
        tot.append(sum(f_world(x, 1.0) for x in xs))
    tot = np.array(tot)
    s = 1.0 if np.mean(tot[:, 2]) > 0 else -1.0  # want sum f ~ -m g = +1.32 N up (upward on part)
    res = dict(tag=tag, n_rows=len(M), unmatched=miss, match_dist_mm_p95=float(1000*np.percentile(dpos, 95)),
               match_dist_mm_max=float(1000*dpos.max()), sign=s, weight_N=MASS*9.81)
    # per-step decomposition
    per = []
    lp_ok = 0
    for t in sorted(steps):
        xs = steps[t]
        k = xs[0]['k']; com = fr[k]['com']
        n = len(xs)
        F = np.array([f_world(x, s) for x in xs])               # (n,3)
        Rn = [x['R'] for x in xs]
        # equilibrium: sum f + m g = 0 ; sum r x f + sum T n = 0 (torsion as known moment)
        Gm = np.zeros((6, 3*n)); b = np.zeros(6)
        b[:3] = -MASS*G_ACC
        for j, x in enumerate(xs):
            r = x['pos'] - com
            Gm[:3, 3*j:3*j+3] = np.eye(3)
            Gm[3:, 3*j:3*j+3] = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            b[3:] -= x['Tor'] * x['R'][0]
        fvec = F.reshape(-1)
        resid = Gm @ fvec - b
        fg_min = np.linalg.pinv(Gm) @ b                         # minimum-norm gravity share
        f_int = fvec - fg_min
        # LP: gravity share with minimal tangential load (internal share maximal), variables >=0 split
        c_obj = []; A_eq = []; bnd = []
        nv = 3*n
        # variables: normal_j (>=0), t1p,t1m,t2p,t2m per contact
        nvars = 5*n
        Ce = np.zeros((6, nvars))
        Ae = []
        for j, x in enumerate(xs):
            Rj = x['R']
            # world force = a*Rn0 + (tp-tm)*R1 + (sp-sm)*R2 ; generate matrix columns of G*(vector)
            r = x['pos'] - com
            Sk = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            cols = [Rj[0], -Rj[0], Rj[1], -Rj[1], Rj[2]]  # not used directly
            base = [(Rj[0], 0), (Rj[1], 1), (Rj[2], 2)]
            vec = [Rj[0], Rj[0], Rj[1], Rj[1], Rj[2]]
            sign = [1, 1, 1, -1, 1]
        # build LP via force components in contact frame: f = fn*n + ft1*t1 + ft2*t2, fn>=0
        # Use variables: fn (>=0), ft1p, ft1m, ft2p, ft2m
        Ae = np.zeros((6, 5*n)); cobj = np.zeros(5*n)
        for j, x in enumerate(xs):
            Rj = x['R']; r = x['pos'] - com
            Sk = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            dirs = [Rj[0], Rj[1], -Rj[1], Rj[2], -Rj[2]]
            for q, dvec in enumerate(dirs):
                col = 5*j + q
                Ae[:3, col] = dvec
                Ae[3:, col] = Sk @ dvec
            cobj[5*j+1:5*j+5] = 1.0
        # torsion moment as known: move to rhs (b already includes torsion)
        bb = b.copy()
        try:
            sol = linprog(cobj, A_eq=Ae, b_eq=bb, bounds=[(0, None)]*(5*n), method='highs')
            if sol.status == 0:
                lp_ok += 1
                xv = sol.x
                fg_lp = np.zeros((n, 3))
                for j, x in enumerate(xs):
                    Rj = x['R']; base5 = xv[5*j:5*j+5]
                    fg_lp[j] = base5[0]*Rj[0] + (base5[1]-base5[2])*Rj[1] + (base5[3]-base5[4])*Rj[2]
                lp_fg = fg_lp
            else:
                lp_fg = None
        except Exception:
            lp_fg = None
        pad_rec = []
        for j, x in enumerate(xs):
            nrm = x['R'][0]
            def tang(v): return v - np.dot(v, nrm)*nrm
            fi = f_int[3*j:3*j+3]; fgj = fg_min[3*j:3*j+3]
            rec = dict(pad=x['pad'], t=t, Fn=float(x['Fn']), Ft=float(np.linalg.norm(tang(F[j]))),
                       Tint=float(np.linalg.norm(tang(fi))), Tgrav=float(np.linalg.norm(tang(fgj))),
                       Tgrav_lp=float(np.linalg.norm(tang(lp_fg[j]))) if lp_fg is not None else float('nan'),
                       slip=float(np.hypot(x['slip'][0], x['slip'][1])),
                       tint_vec=tang(fi).tolist(), slip_vec=(x['slip'][0]*Rj_t1(x) + x['slip'][1]*Rj_t2(x)).tolist(),
                       ftot_vec=tang(F[j]).tolist(), fgrav_vec=tang(fgj).tolist())
            pad_rec.append(rec)
        per.append(dict(t=t, resid=float(np.linalg.norm(resid)), resid_lp=None, pads=pad_rec,
                        Fsum=float(sum(p['Fn'] for p in pad_rec)), F_grav_norm=float(np.linalg.norm(fg_min))))
    res['steps'] = len(per); res['lp_status_ok_frac'] = lp_ok/len(per)
    res['balance_resid_N_median'] = float(np.median([p['resid'] for p in per]))
    res['balance_resid_N_p95'] = float(np.percentile([p['resid'] for p in per], 95))
    res['per_step'] = per
    return res

if __name__ == '__main__':
    out = {}
    out['diagS13B_release'] = run(C, 10.96, 17.96, 'release')
    m, Q, T = load_run('diagS13impr50'); d = mj.MjData(m); PART = m.body('part_S13').id; FREE = m.joint('part_S13_free').qposadr[0]
    out['diagS13impr50_stick'] = run(C2, 10.96, 17.96, 'impratio50')
    # summaries
    for key, rr in out.items():
        pads = {}
        for st in rr['per_step']:
            for p in st['pads']:
                pads.setdefault(p['pad'], []).append(p)
        summ = {}
        for pad, ps in pads.items():  # per-pad summary
            Ti = np.array([p['Tint'] for p in ps]); Tg = np.array([p['Tgrav'] for p in ps])
            Tl = np.array([p['Tgrav_lp'] for p in ps])
            summ[pad] = dict(n=len(ps), mean_Fn=float(np.mean([p['Fn'] for p in ps])),
                             mean_Ft_total=float(np.mean([p['Ft'] for p in ps])),
                             mean_Tint=float(Ti.mean()), mean_Tgrav_minnorm=float(Tg.mean()),
                             ratio_int_to_grav_minnorm=float(Ti.mean()/max(Tg.mean(),1e-9)),
                             mean_Tgrav_lp=float(np.nanmean(Tl)),
                             ratio_int_to_grav_lp=(float(Ti.mean()/np.nanmean(Tl)) if np.nanmean(Tl) > 1e-6 else 'LP assigns no tangential gravity share'),
                             mean_slip_mm_s=float(1000*np.mean([p['slip'] for p in ps])))
        for pad, ps in pads.items():
            cs = []
            for p in ps:
                sv = np.array(p['slip_vec']); tv = np.array(p['tint_vec'])
                if np.linalg.norm(sv) > 2e-5 and np.linalg.norm(tv) > 1e-6:
                    cs.append(float(np.dot(sv, tv)/np.linalg.norm(sv)/np.linalg.norm(tv)))
            cs = np.array(cs)
            summ[pad]['cos_internal_vs_slip_mean'] = float(cs.mean()) if cs.size else None
            summ[pad]['frac_cos_positive'] = float((cs > 0).mean()) if cs.size else None
            summ[pad]['n_cos'] = int(cs.size)
            for key, nm in [('ftot_vec', 'cos_slip_vs_total_tangential'), ('fgrav_vec', 'cos_slip_vs_gravity_share')]:
                cc = []
                for p in ps:
                    sv = np.array(p['slip_vec']); tv = np.array(p[key])
                    if np.linalg.norm(sv) > 2e-5 and np.linalg.norm(tv) > 1e-6:
                        cc.append(float(np.dot(sv, tv)/np.linalg.norm(sv)/np.linalg.norm(tv)))
                summ[pad][nm] = float(np.mean(cc)) if cc else None
        rr['pad_summary'] = summ
        # decay by 1 s bins (all pads)
        bins = {}
        for st in rr['per_step']:
            bins.setdefault(int(st['t']), []).append(st)
        decay = []
        for b in sorted(bins):
            sts = bins[b]
            decay.append(dict(t=b, Fsum=float(np.mean([s['Fsum'] for s in sts])),
                              Tint_sum=float(np.mean([sum(p['Tint'] for p in s['pads']) for s in sts])),
                              Tgrav_sum=float(np.mean([sum(p['Tgrav'] for p in s['pads']) for s in sts])),
                              slip_mm_s=float(1000*np.mean([np.mean([p['slip'] for p in s['pads']]) for s in sts]))))
        rr['decay_1s'] = decay
        rr.pop('per_step')
    Path(OUT).write_text(json.dumps(out, indent=1))
    for key, rr in out.items():
        print(key, {k: rr[k] for k in ['n_rows','unmatched','match_dist_mm_p95','match_dist_mm_max','sign','weight_N','steps','lp_status_ok_frac','balance_resid_N_median','balance_resid_N_p95']})
        for pad, s in rr['pad_summary'].items(): print('  ', pad, {k: (round(v,3) if isinstance(v,float) else v) for k,v in s.items()})
        for dd in rr['decay_1s']: print('   t', dd)
