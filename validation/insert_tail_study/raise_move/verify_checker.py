"""Verify the clearance checker: planted overlaps for the six required class pairs, a known-gap positive control,
classification coverage, and a cross-check of the stocked model against the recorded walk scene at the carry posture.
Kinematic only (no stepping). usage: verify_checker.py [walk_scene_xml]"""
import sys, json, numpy as np, mujoco as mj
import raise_core as RC

def geom_centre_world(d, g):
    return d.geom_xpos[g].copy()

def plant(C, ga, gb, base, tag):
    """Move geom gb (in its own body) so its centre sits on geom ga's centre, then report the checker's minimum for the
    pair class. Restores the model afterwards."""
    m, d = C.m, C.d
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    orig = m.geom_pos[gb].copy()
    body = m.geom_bodyid[gb]
    xb, Rb = d.xpos[body].copy(), d.xmat[body].reshape(3, 3).copy()
    target = d.geom_xpos[ga].copy()
    m.geom_pos[gb] = Rb.T @ (target - xb)
    mj.mj_kinematics(m, d)
    best, viol = C.evaluate()
    key = tuple(sorted((C.cls_of[ga], C.cls_of[gb])))
    res = dict(case=tag, key=list(key), geoms='%s|%s' % (C._gname(ga), C._gname(gb)), planted_centre_offset_mm=0.0,
               checker_min_mm=round(best[key][0] * 1e3, 2) if key in best else None,
               checker_pair=best[key][1] if key in best else None)
    m.geom_pos[gb] = orig
    mj.mj_kinematics(m, d)
    return res

def pick(C, cls, prefer=None, near=None):
    gs = [g for g in C.collide if C.cls_of[g] == cls]
    if prefer:
        gs = [g for g in gs if prefer in C._gname(g)] or gs
    return gs

def nearest(C, ga, cls):
    cen = C.d.geom_xpos
    gs = [g for g in C.collide if C.cls_of[g] == cls]
    dd = [np.linalg.norm(cen[g] - cen[ga]) for g in gs]
    return gs[int(np.argmin(dd))]

def main(scene=None):
    C = RC.Clearance(scene)
    base = np.array([-0.40, 0.0, 0.78, 1, 0, 0, 0.0])
    out = {}
    # 1. coverage: every geom of the model has a class; visual (non-collision) geoms are listed, not checked
    import collections
    out['geoms_total'] = int(C.m.ngeom)
    out['geoms_collision'] = len(C.collide)
    out['geoms_visual'] = int(C.m.ngeom - len(C.collide))
    out['class_counts_collision'] = dict(collections.Counter(C.cls_of[g] for g in C.collide))
    out['unclassified'] = sum(1 for g in range(C.m.ngeom) if C.cls_of[g] is None)
    # 2. planted overlaps (checker must see the pair with a negative minimum)
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    part_g = [g for g in C.collide if C.cls_of[g] == 'part']
    hand_g = [g for g in C.collide if C.cls_of[g] == 'hand']
    rsh_g = [g for g in C.collide if C.cls_of[g] == 'rsh']
    rack_g = [g for g in C.collide if C.cls_of[g] == 'rack']
    torso_g = [g for g in C.collide if C.cls_of[g] == 'torso']
    leg_g = [g for g in C.collide if C.cls_of[g] == 'leg']
    larm_g = [g for g in C.collide if C.cls_of[g] == 'larm']
    cases = []
    # choose the geom of class B nearest to a geom of class A, to keep the planted move small
    cases.append(plant(C, part_g[0], nearest(C, part_g[0], 'torso'), base, 'part|torso'))
    cases.append(plant(C, part_g[0], nearest(C, part_g[0], 'leg'), base, 'part|leg'))
    cases.append(plant(C, hand_g[0], nearest(C, hand_g[0], 'torso'), base, 'hand|torso'))
    cases.append(plant(C, rsh_g[0], nearest(C, rsh_g[0], 'larm'), base, 'arm|left arm'))
    cases.append(plant(C, part_g[0], nearest(C, part_g[0], 'rack'), base, 'part|rack'))
    cases.append(plant(C, hand_g[0], nearest(C, hand_g[0], 'rack'), base, 'hand|rack'))
    out['planted'] = cases
    # 3. agreement control: checker class minimum vs brute-force minimum over ALL geom pairs of the two classes
    #    (no bounding-sphere prefilter, mj_geomDistance with distmax 0.2). Run on the carry state and on a planted state
    #    where one torso geom is moved to a 15 mm gap from a part geom (scan of 1 mm steps; the gap is then measured).
    def brute(ka, kb):
        A = [g for g in C.collide if C.cls_of[g] == ka]
        B = [g for g in C.collide if C.cls_of[g] == kb]
        best = 9e9
        for a_ in A:
            for b_ in B:
                if a_ == b_ or m.geom_bodyid[a_] == m.geom_bodyid[b_]:
                    continue
                best = min(best, mj.mj_geomDistance(m, d, int(a_), int(b_), 0.2, np.zeros(6)))
        return best
    m, d = C.m, C.d
    def agree(tag):
        best, _ = C.evaluate()
        rows = []
        for key in sorted(RC.THRESH):
            if key in RC.IN_HAND:
                continue
            ka, kb = key
            if ka not in C._by_class() or kb not in C._by_class():
                continue
            bf = brute(ka, kb)
            ck = best[key][0] if key in best else 0.2
            cap = RC.THRESH[key] + 0.02     # the checker only evaluates pairs inside threshold + 20 mm (prefilter); compare up to that cap
            rows.append(dict(pair='%s|%s' % key, cap_mm=round(cap * 1e3, 1), checker_mm=round(min(ck, cap) * 1e3, 3),
                             brute_mm=round(min(bf, cap) * 1e3, 3), diff_mm=round(abs(min(ck, cap) - min(bf, cap)) * 1e3, 4)))
        worst = max(r['diff_mm'] for r in rows)
        return dict(state=tag, worst_diff_mm=worst, rows=rows)
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    out['agreement_carry'] = agree('carry posture')
    # planted 15 mm gap: move torso geom gb to 15 mm from part geom ga (first crossing of a 1 mm scan)
    ga, gb = part_g[0], nearest(C, part_g[0], 'torso')
    orig = m.geom_pos[gb].copy(); body = m.geom_bodyid[gb]
    xb, Rb = d.xpos[body].copy(), d.xmat[body].reshape(3, 3).copy()
    u = d.geom_xpos[ga] - d.geom_xpos[gb]; u /= np.linalg.norm(u)
    c0 = d.geom_xpos[gb].copy()
    s = None
    for sv in np.arange(0.0, 0.6, 0.001):
        m.geom_pos[gb] = Rb.T @ (c0 + sv * u - xb); mj.mj_kinematics(m, d)
        if mj.mj_geomDistance(m, d, int(ga), int(gb), 0.2, np.zeros(6)) <= 0.015:
            s = sv; break
    out['agreement_planted_gap'] = agree('torso geom %s moved to part geom %s at the first 15 mm crossing (s=%s)' % (C._gname(gb), C._gname(ga), None if s is None else round(float(s), 3)))
    m.geom_pos[gb] = orig; mj.mj_kinematics(m, d)
    # 4. cross-check of the stocked model against the recorded walk scene at the carry posture
    C.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
    best_a, _ = C.evaluate()
    out['carry_stocked_mm'] = {'%s|%s' % k: round(v[0] * 1e3, 2) for k, v in sorted(best_a.items())}
    if scene:
        C2 = RC.Clearance(scene)
        C2.set_state(base, RC.CARRY_ARM, RC.CARRY_WAIST, RC.CARRY_PITCH)
        best_b, _ = C2.evaluate()
        out['carry_walk_scene_mm'] = {'%s|%s' % k: round(v[0] * 1e3, 2) for k, v in sorted(best_b.items())}
    print(json.dumps(out, indent=1, default=float))

if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else None)
