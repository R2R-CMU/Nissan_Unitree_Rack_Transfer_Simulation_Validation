"""Coordinator items: (a) shoulder error budget at route row 0 for the 5 mm arm-to-torso pair; (b) static grip moment and
its hand-frame direction along the 78 rows of route E4; (c) part-to-rack minimum under +-30 mm and +-5 deg sway of the
base at the final stance (x -0.40, yaw 20) and at range 0.40 yaw 0. Kinematic only. argv[1]: E4 route npz (scratch)."""
import sys, json, math
import numpy as np
import raise_core as RC, raise_eval as RE
from step1_sweep import base_at

def main(e4_path, out):
    C = RC.Clearance()
    res = {}
    base = base_at(-0.40, 0.0, math.radians(20))
    # (a) budget at row 0, pair rsh|torso (min over the pair's geoms)
    C.set_state(base, RC.ROW0_ARM, RC.ROW0_WAIST, RC.PITCH_FIXED)
    d0 = C.evaluate()[0][('rsh', 'torso')][0]
    grads = {}
    for i, n in enumerate(RC.ARM_JOINTS[:4]):
        arm = RC.ROW0_ARM.copy(); arm[i] += 1e-4
        C.set_state(base, arm, RC.ROW0_WAIST, RC.PITCH_FIXED)
        d1 = C.evaluate()[0][('rsh', 'torso')][0]
        grads[n] = (d1 - d0) / 1e-4        # m per rad
    margin = d0 - 0.005
    budget = {n: (math.degrees(margin / abs(g)) if abs(g) > 1e-9 else None) for n, g in grads.items()}
    res['a_row0_rsh_torso_mm'] = round(d0 * 1e3, 3)
    res['a_margin_to_5mm_mm'] = round(margin * 1e3, 3)
    res['a_sensitivity_mm_per_deg'] = {n: round(g * math.pi / 180 * 1e3, 4) for n, g in grads.items()}
    res['a_single_joint_budget_deg'] = {n: (round(b, 3) if b else None) for n, b in budget.items()}
    # (b) static moment along route E4 (78 rows); fixed grip; arm, waist yaw, roll from the route; pitch -0.08
    E4 = np.load(e4_path, allow_pickle=True)
    P = np.asarray(E4['path'], float)
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    g_h, _ = RE.grip_point(C, base_at(-0.40, 0.0, 0.0))
    rows = []
    prev = None; maxturn = 0.0
    Mcarry = None
    for k in range(len(P)):
        C.set_state(base, P[k, :7], P[k, 7:9], RC.PITCH_FIXED)
        C.hand_hist = [C.T_hand.copy()] * 3
        p = C.d.xipos[C.part].copy(); R = C.d.ximat[C.part].reshape(3, 3).copy()
        M = RE.moment_about_grip(C, g_h, [p, p, p], [R, R, R], 0.01)[1]
        n = np.linalg.norm(M); u = M / max(n, 1e-12)
        if prev is not None:
            maxturn = max(maxturn, math.degrees(math.acos(np.clip(np.dot(u, prev), -1, 1))))
        prev = u
        rows.append((k, round(float(n), 4), np.round(u, 3).tolist()))
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    p = C.d.xipos[C.part].copy(); R = C.d.ximat[C.part].reshape(3, 3).copy(); C.hand_hist = [C.T_hand.copy()] * 3
    Mc = RE.moment_about_grip(C, g_h, [p, p, p], [R, R, R], 0.01)[1]
    mags = np.array([r[1] for r in rows])
    res['b_carry_moment_Nm'] = round(float(np.linalg.norm(Mc)), 4)
    res['b_route_rows'] = len(rows)
    res['b_moment_min_max_Nm'] = [round(float(mags.min()), 4), round(float(mags.max()), 4)]
    res['b_max_over_carry'] = round(float(mags.max() / np.linalg.norm(Mc)), 3)
    res['b_max_row_turn_deg_between_rows'] = round(maxturn, 2)
    res['b_rows_sample'] = [rows[i] for i in (0, 20, 40, 60, 77)]
    res['b_row_moment_Nm'] = [r[1] for r in rows]
    # (c) sway: x, y in +-30 mm, yaw +-5 deg; min part|rack over the 27 combinations (values >= 50 mm are lower bounds)
    def sway_min(x0, yaw0_deg):
        worst = None
        for dx in (-0.03, 0.0, 0.03):
            for dy in (-0.03, 0.0, 0.03):
                for dyaw in (-5, 0, 5):
                    C.set_state(base_at(x0 + dx, dy, math.radians(yaw0_deg + dyaw)), RC.ROW0_ARM, RC.ROW0_WAIST, RC.PITCH_FIXED)
                    v = C.evaluate()[0][('part', 'rack')][0]
                    if worst is None or v < worst[0]:
                        worst = (v, dx, dy, dyaw)
        return dict(min_mm=round(worst[0] * 1e3, 2), at_dx_dy_dyaw=worst[1:])
    res['c_final_stance_x-0.40_yaw20_row0'] = sway_min(-0.40, 20.0)
    res['c_range0.40_yaw0_row0'] = sway_min(-0.40, 0.0)
    json.dump(res, open(out, 'w'), indent=1, default=float)
    print(json.dumps({k: v for k, v in res.items() if k not in ('b_row_moment_Nm',)}, indent=1, default=float))

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
