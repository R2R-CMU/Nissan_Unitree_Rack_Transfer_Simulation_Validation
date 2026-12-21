"""Grip moment-capacity screen (planning side; the LP is kinematic-static, the close is a Bench sim).

For each candidate: close the Bench hand (opp_first, open-extra 0.5, seed none, close only, no path), read the contacts
between the hand and the part, and solve a linear program per axis:

  variables per contact: normal force fn >= 0, two tangential components t1, t2 (linearised friction cone, 8 facets,
  inner approximation: |t . d_k| <= mu cos(pi/8) fn).
  Joint limits: for each finger joint j, the torque sum_i J_ij . (fn_i n_i + t1_i t1_i + t2_i t2_i) lies within +-fmax_j,
  where fmax_j is the model's actuator force range (Bench.fmax; thumb_0 2.45 N m, the others 1.4 N m, from trial.xml).
  Contacts with no finger joint (palm, wrist) are excluded from the LP and listed.
  Equilibrium (pure-couple variant only): sum_i F_i = 0; moments: sum_i (r_i x F_i) = s * a  (r_i from the part CoM).
  Moment capacity about a = min(max s, -min s): the largest pure moment about a that the grasp resists in both senses.

Axes: the part's x, y, z (part frame at the close) and the pinch line (through the thumb and opposing-digit contact
centroids). The pinch line is expected to be near zero for a two-digit pinch (cross-check).

Output: small JSON (per candidate: contacts, capacities, grip check, ranking). Run once per screen; new output file only.

Usage: python -B tools/insert_study/grip_capacity.py --pinch P.json --out NEW.json [--ids id1,id2,...]
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from grip_schedule import open_pose, close_pose, opposing_digit, grip_passed

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--ids', default=None, help='comma-separated candidate ids (default: all with ik_ok)')
ap.add_argument('--close-s', type=float, default=1.0)
ap.add_argument('--hold-s', type=float, default=1.0)
ap.add_argument('--approach-s', type=float, default=1.0)
ap.add_argument('--open-extra', type=float, default=0.5)
ap.add_argument('--grip-min-N', type=float, default=3.0)
ap.add_argument('--m-req', type=float, default=None, help='required moment (N m) to rank against')
ap.add_argument('--no-links', action='store_true', help='post-hoc control: ignore link contacts in the LP and grip sums (simulation unchanged, links still touch during close and hold)')
a = ap.parse_args()
if a.out.exists():
    sys.exit('choose a new output file')

from trimstack.grasp_bench import Bench, NAMES, Tq
from trimstack.job import ROOT
import mujoco as mj

pinch = json.loads(a.pinch.read_text())
centre = np.asarray(pinch['slot_centre_m'], float)
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
rows = pinch['candidates']
if a.ids:
    want = a.ids.split(',')
    rows = [r for r in rows if r['id'] in want]
else:
    rows = [r for r in rows if r.get('ik_ok', True) and 'T_wrist_part' in r]
screen = json.loads((a.pinch.parent / 'pinch_rack_screen.json').read_text())
THUMB_DIG = 'thumb'


def digit_name(body):
    for k in ('thumb', 'index', 'middle'):
        if k in body:
            return k
    return None


def tangent_basis(n):
    t = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    t1 = np.cross(n, t); t1 /= np.linalg.norm(t1)
    t2 = np.cross(n, t1)
    return t1, t2


LP_FLAGS = []


def capacity(contacts, part_com, axis_w, zero_net=True, fmax=None):
    """Max and min moment s about unit axis (world) over the contact set; returns (capacity, s_max, s_min).
    zero_net=True: finger forces sum to zero (pure couple). zero_net=False: net force free (balanced outside the fingers).
    Joint rows: |sum_i J_ij . F_i| <= fmax_j for every finger joint j (per-joint, shared by contacts)."""
    N = len(contacts)
    if N == 0:
        return 0.0, None, None
    nv = 3 * N + 1
    Aeq = []; beq = []
    bounds = []
    Aub = []; bub = []
    FN_CAP = 1e3                                        # loose; the joint rows and cones are the real limits
    for i, c in enumerate(contacts):
        n_in = c['n_in']; t1, t2 = c['t1'], c['t2']
        mu_p = c['mu'] * np.cos(np.pi / 8)
        bounds += [(0.0, FN_CAP), (-FN_CAP, FN_CAP), (-FN_CAP, FN_CAP)]
        for k in range(8):
            th = 2 * np.pi * k / 8
            row = np.zeros(nv); row[3 * i] = -mu_p; row[3 * i + 1] = np.cos(th); row[3 * i + 2] = np.sin(th)
            Aub.append(row); bub.append(0.0)
    bounds += [(-1e3, 1e3)]
    # joint torque rows (finger joints only; columns with no motion are skipped)
    for j in range(len(fmax)):
        if not any(np.any(np.abs(c['J'][j]) > 1e-9) for c in contacts):
            continue
        row = np.zeros(nv)
        for i, c in enumerate(contacts):
            Jj = c['J'][j]
            row[3 * i] = Jj @ c['n_in']; row[3 * i + 1] = Jj @ c['t1']; row[3 * i + 2] = Jj @ c['t2']
        Aub.append(row.copy()); bub.append(float(fmax[j]))
        Aub.append(-row); bub.append(float(fmax[j]))
    # equilibrium (pure couple only): net finger force zero
    for comp in (range(3) if zero_net else []):
        row = np.zeros(nv)
        for i, c in enumerate(contacts):
            row[3 * i] = c['n_in'][comp]; row[3 * i + 1] = c['t1'][comp]; row[3 * i + 2] = c['t2'][comp]
        Aeq.append(row); beq.append(0.0)
    # pure moment: sum r x F = s * axis
    for comp in range(3):
        row = np.zeros(nv)
        for i, c in enumerate(contacts):
            r = c['pos'] - part_com
            row[3 * i] = np.cross(r, c['n_in'])[comp]
            row[3 * i + 1] = np.cross(r, c['t1'])[comp]
            row[3 * i + 2] = np.cross(r, c['t2'])[comp]
        row[3 * N] = -axis_w[comp]
        Aeq.append(row); beq.append(0.0)
    Aeq = np.array(Aeq) if Aeq else None; beq = np.array(beq) if beq else None
    Aub = np.array(Aub); bub = np.array(bub)
    cvec = np.zeros(nv); cvec[3 * N] = -1.0
    hi = linprog(cvec, A_ub=Aub, b_ub=bub, A_eq=Aeq, b_eq=beq, bounds=bounds, method='highs')
    cvec2 = np.zeros(nv); cvec2[3 * N] = 1.0
    lo = linprog(cvec2, A_ub=Aub, b_ub=bub, A_eq=Aeq, b_eq=beq, bounds=bounds, method='highs')
    if hi.status != 0 or lo.status != 0:
        LP_FLAGS.append('lp status %d/%d' % (hi.status, lo.status))
        return 0.0, None, None
    for sol in (hi, lo):
        if np.any(sol.x[:3 * N] > 0.99 * FN_CAP) or abs(sol.x[3 * N]) > 0.99e3:
            LP_FLAGS.append('cap-limited solution (force or moment bound reached)')
    s_max = float(hi.x[3 * N]); s_min = float(lo.x[3 * N])
    return float(min(s_max, -s_min)), s_max, s_min


results = []
for row in rows:
    cand_id = row['id']
    Twp = np.asarray(row['T_wrist_part'], float)
    op_raw = np.array([row['open'][k] for k in NAMES])
    cl = np.array([row['close'][k] for k in NAMES])
    digits = row.get('digits') or row.get('contact_digits') or next(c_ for c_ in screen['candidates'] if c_['id'] == cand_id)['digits']
    opp = opposing_digit(digits)

    b = Bench(ROOT, 'part1', spec={'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True})
    m, d = b.m, b.d
    DT = m.opt.timestep
    lo_j = np.array([m.jnt_range[m.joint(k).id][0] for k in NAMES]); hi_j = np.array([m.jnt_range[m.joint(k).id][1] for k in NAMES])
    op = open_pose(op_raw, cl, a.open_extra, lo_j, hi_j)
    part_rest = np.r_[rest0[:3] - centre, rest0[3:7]]
    d.qpos[-7:] = part_rest; d.qvel[:] = 0.0
    b.T = Tq(d.qpos[-7:]); mj.mj_forward(m, d)
    Rot_rest = Rot.from_quat(np.r_[rest0[4:7], rest0[3]])

    def wrist_for(p_bench, R):
        T = np.eye(4); T[:3, :3] = R.as_matrix(); T[:3, 3] = p_bench
        W = T @ np.linalg.inv(Twp)
        return np.r_[W[:3, 3], Rot.from_matrix(W[:3, :3]).as_quat()[[3, 0, 1, 2]]]

    h_grasp = wrist_for(part_rest[:3], Rot_rest)
    h_pre = h_grasp.copy(); h_pre[0] -= 0.12
    d.qpos[:7] = h_pre; d.qpos[b.qi] = op; mj.mj_forward(m, d)

    def run(seconds, p_fn, q_fn):
        n = max(1, int(round(seconds / DT)))
        for k in range(n):
            f = (k + 1) / n
            b.step(p_fn(f), q_fn(f))

    run(a.approach_s, lambda f: h_pre + f * (h_grasp - h_pre), lambda f: op)
    run(a.close_s, lambda f: h_grasp, lambda f: close_pose(f, 'opp_first', op, cl))
    run(a.hold_s, lambda f: h_grasp, lambda f: cl)

    # contacts between the hand (groups 1-4) and the part (group 5)
    part_g = set(np.where(b.groups == 5)[0].tolist())
    hand_g = set(np.where((b.groups >= 1) & (b.groups <= 4))[0].tolist())
    f6 = np.zeros(6)
    com = d.xipos[m.body('trim').id].copy()
    Rpart = d.xmat[m.body('trim').id].reshape(3, 3).copy()
    raw = []
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in hand_g and g2 in part_g) or (g2 in hand_g and g1 in part_g):
            hand_geom = g1 if g1 in hand_g else g2
            if a.no_links and not (m.geom(hand_geom).name or '').startswith('pad_'):
                continue
            mj.mj_contactForce(m, d, i, f6)
            n_frame = np.array(c.frame[:3]).copy()            # geom1 -> geom2
            n_in = n_frame if g2 in part_g else -n_frame       # from the hand onto the part
            body = m.body(m.geom_bodyid[hand_geom]).name
            raw.append(dict(pos=np.array(c.pos).copy(), n_in=n_in, mu=float(c.friction[0]), digit=digit_name(body),
                            body=body, geom=(m.geom(hand_geom).name or body), Fn_sim=abs(float(f6[0])), hand_geom=hand_geom))
    jacp = np.zeros((3, m.nv))
    contacts = []; excluded = []
    for c in raw:
        mj.mj_jac(m, d, jacp, None, c['pos'], m.geom_bodyid[c['hand_geom']])
        J = np.array([jacp[:, int(v)] for v in b.vi])          # (7, 3): dp/dq_j at the contact point
        if not np.any(np.abs(J) > 1e-9):
            excluded.append(dict(body=c['body'], geom=c['geom'], pos_mm=[round(1e3 * float(v), 2) for v in c['pos']]))
            continue
        t1, t2 = tangent_basis(c['n_in'])
        contacts.append(dict(c, J=J, t1=t1, t2=t2))
    # the candidate's digit grip check (before any path motion)
    # grip check on the PADS only (the same measure as the earlier per-digit gate); link contacts are reported separately
    normal = {'thumb': 0.0, 'index': 0.0, 'middle': 0.0}
    link_N = {'thumb': 0.0, 'index': 0.0, 'middle': 0.0}
    for c in raw:
        if c['digit'] in normal:
            if c['geom'].startswith('pad_'):
                normal[c['digit']] += c['Fn_sim']
            else:
                link_N[c['digit']] += c['Fn_sim']
    opp_key = opp if opp in normal else 'middle'
    gp = grip_passed(normal, opp_key, a.grip_min_N)
    # the same check with link contacts counted (the library hold uses link contacts on index and middle)
    normal_all = {k: normal[k] + link_N[k] for k in normal}
    gp_links = grip_passed(normal_all, opp_key, a.grip_min_N)

    # capacities
    axes = {'x': Rpart[:, 0], 'y': Rpart[:, 1], 'z': Rpart[:, 2]}
    th_pts = [c['pos'] for c in contacts if c['digit'] == 'thumb']
    op_pts = [c['pos'] for c in contacts if c['digit'] == opp_key]
    fmax = np.asarray(b.fmax, float)
    cap = {}
    for nm, ax in axes.items():
        cap[nm] = capacity(contacts, com, ax, zero_net=False, fmax=fmax)[0]
    cap_pc = {nm: capacity(contacts, com, ax, zero_net=True, fmax=fmax)[0] for nm, ax in axes.items()}
    pinch_line = None
    if th_pts and op_pts:
        u = np.mean(op_pts, axis=0) - np.mean(th_pts, axis=0)
        if np.linalg.norm(u) > 1e-9:
            pinch_line = u / np.linalg.norm(u)
            cap['pinch_line'] = capacity(contacts, com, pinch_line, zero_net=False, fmax=fmax)[0]
            cap_pc['pinch_line'] = capacity(contacts, com, pinch_line, zero_net=True, fmax=fmax)[0]
    cap_min = min(cap[k] for k in ('x', 'y', 'z'))
    flags = sorted(set(LP_FLAGS)); LP_FLAGS.clear()
    cap_pc_min = min(cap_pc[k] for k in ('x', 'y', 'z'))
    rec = dict(id=cand_id, digits=digits, opp_digit=opp_key, normal_N=normal, link_N=link_N, grip_check_passed=gp,
               grip_check_with_links_passed=(None if a.no_links else gp_links), no_links_variant=bool(a.no_links),
               contacts=[dict(digit=c['digit'], body=c['body'], geom=c['geom'], pos_mm=[round(1e3 * float(v), 2) for v in c['pos']],
                              n_in=[round(float(v), 4) for v in c['n_in']], mu=round(c['mu'], 3),
                              Fn_sim_N=round(c['Fn_sim'], 2)) for c in contacts],
               capacity_Nm={k: round(float(v), 4) for k, v in cap.items()}, capacity_min_xyz_Nm=round(float(cap_min), 4),
               pure_couple_capacity_Nm={k: round(float(v), 4) for k, v in cap_pc.items()},
               pure_couple_min_xyz_Nm=round(float(cap_pc_min), 4),
               pinch_line_unit=(None if pinch_line is None else [round(float(v), 4) for v in pinch_line]),
               thumb_centroid_mm=([round(1e3 * float(v), 2) for v in np.mean(th_pts, axis=0)] if th_pts else None),
               opp_centroid_mm=([round(1e3 * float(v), 2) for v in np.mean(op_pts, axis=0)] if op_pts else None),
               excluded_non_finger_contacts=excluded, lp_flags=flags)
    if a.m_req is not None:
        rec['m_req_Nm'] = a.m_req
        rec['passes_moment_pure_couple'] = bool(cap_pc_min >= a.m_req)
        rec['passes_moment_upper_bound_only'] = bool(cap_min >= a.m_req)
    results.append(rec)
    print(json.dumps({k: rec[k] for k in ('id', 'opp_digit', 'grip_check_passed', 'normal_N', 'link_N', 'capacity_Nm', 'pure_couple_capacity_Nm')}), flush=True)

results.sort(key=lambda r: (not r['grip_check_passed'], -r['pure_couple_min_xyz_Nm']))
out = dict(scope='grip moment capacity (static LP on Bench contacts at the opp_first close, close only)',
           fmax_Nm=[round(float(v), 3) for v in b.fmax], friction_source='model contact friction (c.friction[0])', cone_facets=8,
           ranking_metric='grip_check_passed first, then pure_couple_min_xyz_Nm (zero net finger force); capacity_Nm (net force free) is an upper bound',
           opp_first_open_extra=a.open_extra, m_req_Nm=a.m_req, candidates=results,
           ranking=[r['id'] for r in results])
a.out.parent.mkdir(parents=True, exist_ok=True)
a.out.write_text(json.dumps(out, indent=1, default=float))
print('ranking:', [(r['id'], r['pure_couple_min_xyz_Nm'], r['capacity_min_xyz_Nm'], r['grip_check_passed']) for r in results], flush=True)
