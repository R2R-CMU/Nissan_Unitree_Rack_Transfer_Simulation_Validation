"""VERSION 7f = 7e with a new reading of the slot (step 5 and its decision); steps 1 to 4 unchanged. 7e failed its unseen test: a divider moved by 3 mm was accepted (a) when the
held part hid its side and points on its narrow FRONT EDGE were read instead, (b) when only the cheek was seen. 7f:
 - the far wall (for D01: divider D01) must be read BY NAME; the cheek never stands in for it. The cheek is almost never visible from the waiting point: ITS POSITION IS NOT MEASURED, it is taken from
   the nominal or surveyed rack (assumption: slot widths surveyed once at set-up). If it is seen, it is checked like the wall.
 - only points more than EDGE behind the front border, away from corners and upper border; count before any cap; enough points, enough seen depth, slopes certain enough (SLOPE_SE); all on one plane; turn and lean limited.
 - shelf: the strip in the own slot, beside the MEASURED wall; else the same board in the other slots of the row, plane through all of it, taken at the slot. Both: they must agree. Output says which source.
 - a burr or a bent front edge is NOT measured (its points are left out on purpose).
VERSION 7e = 7d with one change in the decision, found in the review of 7d: another pose that explains the points BETTER than the chosen one is never ruled out by
free space (7d: it was, if it was seen through on 2 % of its rays; the chosen pose passed just below 2 %). New output: faces = the slot faces really measured.
VERSION 7 = version 6 with (a) the faces of the slot read at EVERY pixel (version 6: every 4th; the shelf in D01 then had 3 to 53 points and half of the
good frames were refused in the test on walks 22-26), (b) only faces near the points in the fit (time). Walks 22-26 count as development from here on.
RACK IN THE SAME PICTURE (POLICY SIDE: no truth in this file). Pose of the whole destination rack in the camera frame from one wrist
depth image, then the slot D01 against the held part. Rack CAD: the 42 boxes of target_cart in approach.xml (policy model).
1 POINTS  every 6th pixel, 0.06 to 2.5 m; removed: robot (links and margins of the hand fit; whole robot since wrist_fit v5; joints and calibration) and held part (8 mm around the pose of the hand fit).
2 FIT     every point to the nearest camera-facing box face (exact distance, no samples), point-to-plane, all faces in ONE rigid pose.
          Starts: expected pose, +-20 mm along x,y,z, +-40 mm into the rack, +-2.5 deg about x,y,z; coarse 400 points, the 5 best DIFFERENT ones go on; full 2000 points.
3 SELECT  smallest truncated mean distance (cap 10 mm) over the points inside the rack box.
4 REFUSE  second solution: the fit moved by one or two slot pitches (y) or one row (z), refined again, must cost at least SECOND x the best, counted
          over the points that at least one of the two poses explains (parts standing in the rack belong to neither); or, if it does not cost less than the chosen pose, it is ruled out by FREE SPACE:
          at least THROUGH_ALT of the rays that would hit the moved rack are measured more than THROUGH_M behind it. The rack repeats itself every slot
          pitch, so points alone cannot decide between D01 and its neighbour. Rays without a depth reading give no evidence (then: refusal).
          The chosen pose itself must be seen through on less than THROUGH_OWN of its rays;
          too few points on any of the three directions; residual too large; share of rack points unexplained too large; moved too far from the expected pose.
5 LOCAL   the rack is fitted again WITHOUT the points on the faces that bound the slot (shelf, two walls); then the signed distance of the
          points of each face to that fit (7f: rules above): the local difference of the slot from the rest of the rack. Refused above LOCAL_MM, if turned or not one plane, or if two shelf readings disagree.
NOT SEEN at the waiting point: the near wall (cheek for D01), except from unusual stands; a part already standing in the slot (the flow must know from another picture that the slot is free).
          An error of the held part's pose goes 1:1 into T_part_slot. The reading of the far wall is the median over the depth that was seen, not the value at the mouth; a wall turned by up to
          TURN_MAX (0.25 deg) is accepted: up to 2 mm at 450 mm depth.
6 STATUS  slot 'measured' = far wall AND shelf read; only then ok. Otherwise rack_ok may be true, but ok is false with the reason 'slot itself not seen' and T_part_slot rests on the rack CAD alone.
LIMITS, set on walk 21 (142 frames h21, synthetic D01 view included): SECOND 1.25: a pose one pitch off scores 0.96..1.01 at best, the correct pose with a 3 mm
moved wall 1.41 at worst. THROUGH_*: correct pose at most 0.013 on walk 21 (3 mm moved shelf), a pose one
pitch off that the points cannot rule out at least 0.033 there. On walks 22-26 the two overlap: correct pose up to 0.025 (wall -3 mm), one pitch off from 0.021 as the alternative
seen from a correct pose; as the chosen pose itself down to 0.009 (walk 21: 0.001). The change of 7e refuses one correct frame of walk 21 (tolerances +-1 mm).
So free space alone does not separate them; no wrong pose was accepted in 851 + 520 development and review frames, because the points decide as well.
RES_MAX 1.2: +-1 mm tolerances reach 0.95; the residual does NOT recognise a pose one pitch off (0.26). LOCAL_MM 2: goal of the measurement.
Output T_part_slot: rack frame shifted by the measured local differences (up: shelf, side: far wall), so nominal slot = real slot; not turned.
Output: T_part_rack = inverse(T_cam_part) T_cam_rack, with T_cam_part = inverse(X) T_wrist_part. The calibration X enters through the robot mask and through T_cam_part. It cancels in part against rack ONLY IF T_wrist_part
comes from the same picture and was calculated with the same X.
USE measure() or after_hand_fit(), not estimate(): estimate() is the calculation alone. It checks that joints and poses are finite, but not that the poses are rigid, nor size, unit or age of the picture; a missing picture or an unknown slot is an exception.
After a refusal the answer can still contain T_part_slot: always look at ok first. The wrist model of the hand fit must be the one the calibration was made for; nothing here checks that.
NOT NOTICED, by this module (tests show both):
          A MISSING PART. estimate() believes the T_wrist_part it is given and accepts the picture without the part. The hand fit refused it in two pictures with nothing else near the hand.
          With another part within 30 mm the hand fit accepted 9 of 12, all wrong (see wrist_fit). measure() does not replace the check that the part is still in the hand.
          A WRONG CAMERA CALIBRATION, because it cancels. With 5 mm / 1 deg the answer changes by less than 0.5 mm and 0.1 deg (two pictures) and is accepted. The hand fit has no check for it either.
          Every step that puts this result together with joint values does feel the error. The calibration needs a check of its own.
NOT TESTED: the near wall (cheek) was not seen in any of the 326 stored answers of the trial on two open stands, so its limit is tested only with a set value. Slot D02 has a table entry, but no stored result; measure() takes D01 only.
          Joints from another moment than the picture, and an error of the depth scale, are not noticed by a check of their own.
UNSEEN TEST of 2026-12-24 of the frozen prototype (sha256 2a9eae86...), whose calculation this module repeats: all registered goals reached, recounted independently.
          0 wrong in 374 accepted pictures with a calibration error of up to 2 mm / 0.5 deg per axis (wrong: more than 2 mm sideways or up, 5 mm into the slot, or 1 deg), 0 of 165 planted rack errors accepted.
          Five stands of five walks (a sixth walk failed before the picture), simulated ideal depth, exact joints, arm set into a borrowed posture, one grasp, waiting pose only. No proof for a real camera.
          The pictures of one stand are not independent: 0 bad stands of 5 only says that fewer than 45 % are bad (95 %)."""
import time
from pathlib import Path
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from . import inhand as ih
from . import wrist_fit as wf


def _ang(A, B):
    return float(np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1))))


STRIDE, N_COARSE, N_FULL, KEEP = 6, 400, 2000, 5
T_OFF, R_OFF = .020, 2.5
FAR_OFF = .040; SAME_MM, SAME_DEG = 4., 1.
COARSE = (.060, .050, .040, .030, .020, .015, .010, .008); FULL = (.010, .006, .005, .004, .003, .003, .003, .003, .003, .003); CAP = .010
Z_FAR = 2.5; N_RAYS, THROUGH_M, THROUGH_OWN, THROUGH_ALT = 3000, .010, .020, .020; SECOND, RES_MAX_MM, UNEXPL_MAX, MIN_DIR, MOVE_MM, MOVE_DEG = 1.25, 1.2, .45, 100, 50., 5.
PITCH_Y, ROWS_Z = .1412, (.286, .096)
SLOT = np.array([0., -.2475, 1.17])        # mouth of D01 in the rack frame (scene.json, public design)
LOCAL = {'D01': (-.2475, {'shelf': ('target_row1_shelf', 2), 'far wall (divider D01)': ('target_divider_D01', 1), 'near wall (cheek)': ('target_cheek0_1', 1)}),
         'D02': (-.3885, {'shelf': ('target_row1_shelf', 2), 'far wall (divider D02)': ('target_divider_D02', 1), 'near wall (divider D01)': ('target_divider_D01', 1)})}; LOCAL_MM, LOCAL_BAND, LOCAL_CAP, N_REST = 2.0, .010, 3000, 1000
TESTED = ('D01',)
EDGE, TOP, CORNER, STRIP, SIDE, DEEP = .010, .005, .008, .003, .010, .55         # m: margins to front border, upper border, shelf (walls), measured wall (own strip), other walls (board); deepest point used
FACE_N, FACE_DEPTH, BOARD_N, SLOPE_SE, TURN_MAX, OUT_MAX, BEND_MAX, AGREE_MAX = 30, .015, 300, .08, .25, .10, .6, .7        # points, m, points, deg, deg, share, mm, mm
class Rack:
    def __init__(self, est):
        self.est = est; m = ih._kinematics(str(Path(self.est.root).resolve())); b = m.body('target_cart').id; self.names, C, N, U, Vv, A, B, own = [], [], [], [], [], [], [], []
        self.BR, self.BC, self.BS = [], [], []; Rb = np.zeros(9); mj.mju_quat2Mat(Rb, m.body_quat[b]); Rb = Rb.reshape(3, 3); lo, hi = [], []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b: continue
            if m.geom_type[g] != mj.mjtGeom.mjGEOM_BOX: raise ValueError('rack geom is not a box')
            Rg = np.zeros(9); mj.mju_quat2Mat(Rg, m.geom_quat[g]); Rg = Rb @ Rg.reshape(3, 3); c = Rb @ m.geom_pos[g] + m.body_pos[b]; s = m.geom_size[g]; self.names.append(m.geom(g).name); e = np.abs(Rg) @ s; lo.append(c - e); hi.append(c + e)
            self.BR.append(Rg); self.BC.append(c); self.BS.append(s.copy())
            for a in range(3):
                for q in (1, -1): i, j = (a + 1) % 3, (a + 2) % 3; C.append(c + q * s[a] * Rg[:, a]); N.append(q * Rg[:, a]); U.append(Rg[:, i]); Vv.append(Rg[:, j]); A.append(s[i]); B.append(s[j]); own.append(len(self.names) - 1)
        self.C, self.N, self.U, self.Vv, self.A, self.B, self.own = map(np.array, (C, N, U, Vv, A, B, own)); self.lo, self.hi = np.min(lo, 0), np.max(hi, 0); self.cN, self.cU, self.cV = (np.einsum('ij,ij->i', self.C, x) for x in (self.N, self.U, self.Vv))
        self.fN, self.fU, self.fV = (x.T.astype(np.float32) for x in (self.N, self.U, self.Vv)); self.fcN, self.fcU, self.fcV, self.fA, self.fB = (x.astype(np.float32) for x in (self.cN, self.cU, self.cV, self.A, self.B))
        e = np.abs(self.U) * self.A[:, None] + np.abs(self.Vv) * self.B[:, None]; self.flo, self.fhi = self.C - e, self.C + e; self.ffl, self.ffh = self.flo.astype(np.float32), self.fhi.astype(np.float32)
        self.fBR, self.fBC, self.fBS = ([np.asarray(x, np.float32) for x in q] for q in (self.BR, self.BC, self.BS))
        o = [np.zeros(6)] + [np.r_[q * T_OFF * e, 0, 0, 0] for e in np.eye(3) for q in (1, -1)] + [np.r_[0, 0, 0, q * np.radians(R_OFF) * e] for e in np.eye(3) for q in (1, -1)] + [np.r_[q * FAR_OFF, 0, 0, 0, 0, 0] for q in (1, -1)]; self.off = np.array(o)
    def near(self, p, d):
        """Faces whose box, grown by d, holds at least one point (all faces if none does)."""
        p = p.astype(np.float32); lo, hi = self.ffl - np.float32(d), self.ffh + np.float32(d); k = np.ones((len(p), len(lo)), bool)
        for j in range(3): k &= (p[:, j, None] > lo[:, j]) & (p[:, j, None] < hi[:, j])
        k = k.any(0); return k if k.any() else np.ones(len(k), bool)
    def dist(self, P, R, t): p = (P - t) @ R; return np.minimum(self.match(p, -t @ R, self.near(p[::max(len(p) // 250, 1)], .06))[1], CAP)      # a point whose face is left out counts as unexplained (>= CAP) all the same
    @staticmethod
    def ratio(db, da): u = (db < CAP) | (da < CAP); return float(da[u].mean() / max(db[u].mean(), 1e-6)) if u.any() else 0.
    def other(self, R2, t2, dif, db, F, Yd, Yz):
        """mm, deg to the chosen pose; point ratio; free-space share (only computed when the points do not rule the pose out)."""
        q = self.ratio(db, self.dist(F, R2, t2)); return (*dif(R2, t2), q, self.through(Yd, Yz, R2, t2) if q < SECOND else -1.)
    def through(self, D, Z, R, t):
        """Share of the rays D (z = 1, measured depth Z) that hit the rack in pose R, t and are measured more than THROUGH_M behind the first hit."""
        o, d = (-t @ R).astype(np.float32), (D @ R).astype(np.float32); best = np.full(len(D), np.inf, np.float32)
        for Rg, c, s in zip(self.fBR, self.fBC, self.fBS):
            oo, dd = (o - c) @ Rg, d @ Rg; dd = np.where(np.abs(dd) < 1e-9, 1e-9, dd); a, b = (-s - oo) / dd, (s - oo) / dd; lo, hi = np.minimum(a, b).max(1), np.maximum(a, b).min(1); h = (lo < hi) & (lo > 0) & (lo < best); best[h] = lo[h]
        h = best < Z_FAR - .02; return float((Z[h] > best[h] + THROUGH_M).mean()) if h.sum() >= 100 else 0.
    def match(self, p, c, only=None):
        """p: points, c: camera centre, both in the rack frame. Signed plane distance, distance, face index of the nearest camera-facing face."""
        f = np.nonzero(self.N @ c > self.cN + 1e-4)[0]; f = f if only is None else f[only[f]]; q = p.astype(np.float32); dn = q @ self.fN[:, f] - self.fcN[f]; du = np.maximum(np.abs(q @ self.fU[:, f] - self.fcU[f]) - self.fA[f], 0); dv = np.maximum(np.abs(q @ self.fV[:, f] - self.fcV[f]) - self.fB[f], 0); D = dn * dn + du * du + dv * dv
        k = D.argmin(1); i = np.arange(len(p)); g = f[k]; return np.einsum('ij,ij->i', p, self.N[g]) - self.cN[g], np.sqrt(D[i, k].astype(float)), g       # float32 only for the choice of the face
    def fit(self, P, R, t, ths, only=None):
        if only is None: only = self.near((P[::max(len(P) // 100, 1)] - t) @ R, ths[0] + .05)
        for th in ths:
            p = (P - t) @ R
            r, D, f = self.match(p, -t @ R, only); k = D < th
            if k.sum() < 30: return R, t
            n = self.N[f[k]]; q = p[k] - SLOT; w = np.minimum(1., .001 / np.maximum(np.abs(r[k]), 1e-9)); J = np.column_stack([n, np.cross(q, n)]); dx = np.linalg.solve(J.T @ (J * w[:, None]) + np.diag([1e-3] * 3 + [1e-4] * 3), J.T @ (r[k] * w)); dx[:3] = np.clip(dx[:3], -.03, .03); dx[3:] = np.clip(dx[3:], -.05, .05)
            dR = Rotation.from_rotvec(dx[3:]).as_matrix(); t = t + R @ (dx[:3] + SLOT - dR @ SLOT); R = R @ dR      # turn about the slot mouth
            if th <= .003 and np.abs(dx[:3]).max() < 2e-5 and np.abs(dx[3:]).max() < 2e-5: break
        return R, t
    def cost(self, P, R, t): return float(self.dist(P, R, t).mean() * 1e3)
    def points(self, depth, joints, T_wrist_part):
        _, d = ih._fk(self.est.root, np.asarray(joints, float)); H = d.body('right_wrist_yaw_link'); Rw, pw = H.xmat.reshape(3, 3), H.xpos; X = self.est.cal['X']; h, w = depth.shape; K = ih.intrinsics((h, w)); v, u = np.mgrid[0:h:STRIDE, 0:w:STRIDE].reshape(2, -1); z = depth[v, u].astype(float)
        ok = np.isfinite(z) & (z > .06); v, u, z = v[ok], u[ok], np.minimum(z[ok], Z_FAR); C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]); keep = self.free(C, joints, T_wrist_part, (d, Rw, pw)); return C[keep], (v[keep], u[keep])
    def free(self, C, joints, T_wrist_part, fk=None):
        """True for camera points that belong neither to the robot (margin per link from the hand fit, else 12 mm) nor to the held part (8 mm)."""
        X = self.est.cal['X']
        if fk is None: _, d = ih._fk(self.est.root, np.asarray(joints, float)); H = d.body('right_wrist_yaw_link'); fk = d, H.xmat.reshape(3, 3), H.xpos
        d, Rw, pw = fk; P = C @ X[:3, :3].T + X[:3, 3]; keep = np.ones(len(P), bool); W = P @ Rw.T + pw
        for g, tree, c, r in self.est.links:
            x = getattr(self.est, 'margin', {}).get(g, .012); L = (W - d.geom_xpos[g]) @ d.geom_xmat[g].reshape(3, 3); near = np.nonzero(keep & (np.linalg.norm(L - c, axis=1) < r + x))[0]
            if len(near): keep[near[tree.query(L[near], distance_upper_bound=x)[0] <= x]] = False
        T = np.asarray(T_wrist_part, float); L = (P - T[:3, 3]) @ T[:3, :3]; near = np.nonzero(keep & (np.linalg.norm(L, axis=1) < self.est.radius + .008))[0]
        if len(near): keep[near[self.est.tree.query(L[near], distance_upper_bound=.008)[0] <= .008]] = False
        return keep
    def region(self, depth, joints, T_wrist_part, R, t, lo, hi):
        """EVERY pixel whose point lies in the box lo..hi of the rack frame, robot and held part removed: (points, count before the cap). At most LOCAL_CAP, evenly spread."""
        none = np.zeros((0, 3)); ax = [np.linspace(lo[j], hi[j], 25 if hi[j] - lo[j] > .03 else 2) for j in range(3)]
        if np.any(hi <= lo): return none, 0
        c = np.array(np.meshgrid(*ax, indexing='ij')).reshape(3, -1).T @ R.T + t; c = c[c[:, 2] > .05]; h, w = depth.shape; K = ih.intrinsics((h, w))
        if not len(c): return none, 0
        u = c[:, 0] / c[:, 2] * K[0, 0] + K[0, 2]; v = c[:, 1] / c[:, 2] * K[1, 1] + K[1, 2]; u0, u1, v0, v1 = max(int(u.min()) - 3, 0), min(int(u.max()) + 4, w), max(int(v.min()) - 3, 0), min(int(v.max()) + 4, h)
        if u1 <= u0 or v1 <= v0: return none, 0
        vv, uu = np.mgrid[v0:v1, u0:u1].reshape(2, -1); z = depth[vv, uu].astype(float); ok = np.isfinite(z) & (z > .06) & (z < Z_FAR); vv, uu, z = vv[ok], uu[ok], z[ok]; Cc = np.column_stack([(uu - K[0, 2]) * z / K[0, 0], (vv - K[1, 2]) * z / K[1, 1], z]); p = (Cc - t) @ R
        k = np.all((p > lo) & (p < hi), axis=1); Cc, p = Cc[k], p[k]; n = len(p)
        if n > LOCAL_CAP: j = np.linspace(0, n - 1, LOCAL_CAP).astype(int); Cc, p = Cc[j], p[j]
        if not len(p): return none, 0
        k = self.free(Cc, joints, T_wrist_part); return p[k], int(round(n * k.mean()))
    @staticmethod
    def plane(v, x, y, at=None):
        """v (mm) over x, y (m), robust: value = median (or the plane at the point at), slopes in deg with standard error (a quarter of the points counts as independent, scatter at least 0.05 mm), share off the plane."""
        x0, y0 = (np.median(x), np.median(y)) if at is None else at; A = np.column_stack([np.ones(len(v)), x - x0, y - y0]); w = np.abs(v - np.median(v)) < 3.
        for _ in range(4):
            if w.sum() < 10: return None
            f = np.linalg.lstsq(A[w], v[w], rcond=None)[0]; r = v - A @ f; s = 1.4826 * float(np.median(np.abs(r[w]))); w = np.abs(r) < max(3 * s, .3)
        se = np.sqrt(np.diag(np.linalg.pinv(A[w].T @ A[w])) * 4) * max(s, .05); g = lambda q: float(np.degrees(q / 1e3)); return dict(at=float(f[0]), sx=g(f[1]), sy=g(f[2]), ex=g(se[1]), ey=g(se[2]), out=float((~w).mean()))
    def side_face(self, g, axis, sy, R, t):
        """The face of the box g that looks into the slot, None if the camera is behind it."""
        i = self.names.index(g); own = np.nonzero((self.own == i) & (np.abs(self.N[:, axis]) > .9))[0]; mid = np.array([.2, sy, SLOT[2]]); f = next((f for f in own if self.N[f] @ mid > self.cN[f]), None); return None if f is None or self.N[f] @ (-t @ R) <= self.cN[f] + 1e-4 else f
    def read_wall(self, depth, joints, T, R, t, g, sy, top):
        f = self.side_face(g, 1, sy, R, t); no = lambda n, why: dict(n=n, mm=None, normal=None if f is None else self.N[f].round(3).tolist(), why=why)
        if f is None: return no(0, 'camera behind the face')
        y = self.C[f][1]; p, n = self.region(depth, joints, T, R, t, np.array([self.flo[f][0] + EDGE, y - LOCAL_BAND, top + CORNER]), np.array([min(self.fhi[f][0], DEEP), y + LOCAL_BAND, self.fhi[f][2] - TOP]))
        if len(p) < FACE_N: return no(n, 'too few points')
        if np.subtract(*np.percentile(p[:, 0], [95, 5])) < FACE_DEPTH: return no(n, 'too little depth seen')
        v = (p @ self.N[f] - self.cN[f]) * 1e3; q = self.plane(v, p[:, 0], p[:, 2])
        if q is None or q['ex'] > SLOPE_SE or q['ey'] > SLOPE_SE: return no(n, 'slope not certain')
        return dict(n=n, mm=round(float(np.median(v)), 3), normal=self.N[f].round(3).tolist(), turn=round(q['sx'], 3), lean=round(q['sy'], 3), off=round(q['out'], 3), depth_mm=round(1e3 * float(np.subtract(*np.percentile(p[:, 0], [95, 5]))), 1))
    def read_shelf(self, depth, joints, T, R, t, g, sy, wall, near):
        """wall: y of the far wall as measured, near: y of the other wall (CAD), both the faces that look into the slot."""
        f = self.side_face(g, 2, sy, R, t); out = dict(n=0, mm=None, normal=None if f is None else self.N[f].round(3).tolist(), source=None)
        if f is None: return dict(out, why='camera behind the face')
        z = self.C[f][2]; x0, x1 = self.flo[f][0] + EDGE, min(self.fhi[f][0], DEEP); s = 1. if near > wall else -1.; a, b = sorted((wall + s * STRIP, near - s * STRIP)); own = board = None
        p, n = self.region(depth, joints, T, R, t, np.array([x0, a, z - LOCAL_BAND]), np.array([x1, b, z + LOCAL_BAND])); out['n'] = n
        if len(p) >= FACE_N and np.subtract(*np.percentile(p[:, 0], [95, 5])) >= FACE_DEPTH: v = (p[:, 2] - z) * 1e3; own = float(np.median(v)); out.update(own=round(own, 3), off=round(float((np.abs(v - own) > .8).mean()), 3))
        lim = [(c[1] - q[1], c[1] + q[1]) for c, q in zip(self.BC, self.BS) if q[1] < .006 and c[2] - q[2] < z + .010 and c[2] + q[2] > z + .050]
        p, n = self.region(depth, joints, T, R, t, np.array([x0, self.flo[f][1], z - LOCAL_BAND]), np.array([x1, self.fhi[f][1], z + LOCAL_BAND])); k = (p[:, 1] < a - STRIP - SIDE) | (p[:, 1] > b + STRIP + SIDE)
        for l, h in lim: k &= (p[:, 1] < l - SIDE) | (p[:, 1] > h + SIDE)
        p = p[k]; out['n_board'] = len(p)
        if len(p) >= BOARD_N:
            v = (p[:, 2] - z) * 1e3; at = (0., sy); q = self.plane(v, p[:, 0], p[:, 1], at)
            if q is not None and q['ex'] <= SLOPE_SE and q['ey'] <= SLOPE_SE:
                A = np.column_stack([np.ones(len(p)), p[:, 0], p[:, 1] - sy, (p[:, 1] - sy) ** 2]); w = np.abs(v - q['at'] - np.radians(q['sx']) * 1e3 * p[:, 0] - np.radians(q['sy']) * 1e3 * (p[:, 1] - sy)) < 1.5; c = np.linalg.lstsq(A[w], v[w], rcond=None)[0]
                board = q['at']; out.update(board=round(board, 3), bend=round(float(c[0]) - board, 3), turn=round(q['sx'], 3), lean=round(q['sy'], 3), off=max(out.get('off', 0.), round(q['out'], 3)))
        if own is None and board is None: return dict(out, why='too few points')
        return dict(out, mm=round(board if own is None else own, 3), source='board in the other slots' if own is None else 'own strip', agree=None if own is None or board is None else round(own - board, 3))
    def estimate(self, depth, joints, T_wrist_part, T_cam_rack0, tm=None, slot='D01'):
        no = lambda why: dict(ok=False, rack_ok=False, reason=why); T, T0 = np.asarray(T_wrist_part, float), np.asarray(T_cam_rack0, float); j = np.asarray(joints, float)
        if j.shape != (43,) or not np.isfinite(j).all() or T.shape != (4, 4) or T0.shape != (4, 4) or not np.isfinite(T).all() or not np.isfinite(T0).all(): return no('input missing')
        try: return self._estimate(depth, j, T, T0, tm, slot)
        except (np.linalg.LinAlgError, ValueError, FloatingPointError) as e: return no('numerical failure: ' + type(e).__name__)
    def after_hand_fit(self, depth, joints, part, T_cam_rack0, slot='D01'):
        """For a live program that runs the hand fit as a job of its own: the rack fit runs only if part, the answer of WristFit.waiting_point, is an accepted one. Bad input is a refusal, not an exception.
        part must belong to THIS picture and THESE joints: nothing here can check that. T_cam_rack0: expected rack pose in the camera frame."""
        part = part if isinstance(part, dict) else {}
        if not part.get('ok'):
            why = 'hand fit refused: %s' % part.get('reason', 'no answer')
        else:
            why = self.est._bad_input(depth, joints, part.get('T_wrist_part'), 0.)
            why = why or ('expected rack pose invalid' if not wf._is_pose(wf._array(T_cam_rack0)) else 'slot not tested' if slot not in TESTED else None)
        return dict(ok=False, rack_ok=False, reason=why) if why else self.estimate(depth, joints, part['T_wrist_part'], T_cam_rack0, None, slot)

    def measure(self, depth, joints, last, age_s, T_cam_rack0, slot='D01'):
        """Hand fit and rack fit of the SAME picture, returned as (part, rack). depth, joints, last, age_s: as for WristFit.waiting_point, which checks them."""
        part = self.est.waiting_point(depth, joints, last, age_s)
        return part, self.after_hand_fit(depth, joints, part, T_cam_rack0, slot)

    @staticmethod
    def distinct(S, n):
        """The n best of the sorted (cost, R, t) that are at least SAME_MM or SAME_DEG apart at the slot: copies of one false minimum must not fill the list."""
        out = []
        for c in S:
            if all(np.linalg.norm(c[1] @ SLOT + c[2] - o[1] @ SLOT - o[2]) * 1e3 >= SAME_MM or _ang(c[1], o[1]) >= SAME_DEG for o in out): out.append(c)
            if len(out) == n: break
        return out
    def _estimate(self, depth, joints, T_wrist_part, T_cam_rack0, tm=None, slot='D01'):
        tm = {} if tm is None else tm; a = time.perf_counter(); out = dict(ok=False, rack_ok=False); T0 = np.asarray(T_cam_rack0, float); X = self.est.cal['X']
        def lap(k):
            nonlocal a; b = time.perf_counter(); tm[k] = tm.get(k, 0) + b - a; a = b
        P, _ = self.points(depth, joints, T_wrist_part); Y = P[np.linspace(0, len(P) - 1, min(N_RAYS, len(P))).astype(int)]; Yd, Yz = Y / Y[:, 2:], Y[:, 2]; P = P[P[:, 2] < Z_FAR - 1e-6]; p = (P - T0[:3, 3]) @ T0[:3, :3]; P = P[np.all((p > self.lo - .08) & (p < self.hi + .08), axis=1)]; out['points'] = len(P); lap('points')
        if len(P) < 500: return dict(out, reason='rack not visible')
        Q, S = P[np.linspace(0, len(P) - 1, N_COARSE).astype(int)], []
        wide = self.near((Q[::4] - T0[:3, 3]) @ T0[:3, :3], .15)
        for o in self.off:
            dR = Rotation.from_rotvec(o[3:]).as_matrix(); R, t = T0[:3, :3] @ dR, T0[:3, 3] + T0[:3, :3] @ (o[:3] + SLOT - dR @ SLOT); R, t = self.fit(Q, R, t, COARSE[:3], wide); S.append((self.cost(Q, R, t), R, t))
        S.sort(key=lambda x: x[0]); S = [(self.fit(Q, R, t, COARSE[3:])) for _, R, t in self.distinct(S, KEEP)]; lap('coarse'); F = P[np.linspace(0, len(P) - 1, min(N_FULL, len(P))).astype(int)]
        S = [(self.cost(F, R, t), R, t) for R, t in S]; S.sort(key=lambda x: x[0]); S = [self.fit(F, R, t, FULL) for _, R, t in self.distinct(S, 2)]; S = sorted(((self.cost(F, R, t), R, t) for R, t in S), key=lambda x: x[0]); best, R, t = S[0]; lap('full')
        Fh = F[::2]; db = self.dist(Fh, R, t); mouth = lambda R, t: R @ SLOT + t; dif = lambda R2, t2: (float(np.linalg.norm(mouth(R2, t2) - mouth(R, t)) * 1e3), _ang(R2, R)); alias = []
        for dy, dz in [(s * PITCH_Y, 0) for s in (1, -1)] + [(0, s * z) for z in ROWS_Z for s in (1, -1)] + [(2 * PITCH_Y, 0), (-2 * PITCH_Y, 0)]:
            R2, t2 = self.fit(Q, R, t + R @ np.array([0, dy, dz]), (.015, .010, .006, .004, .003)); alias.append(self.other(R2, t2, dif, db, Fh, Yd, Yz))
        for c2, R2, t2 in S[1:]: alias.append(self.other(R2, t2, dif, db, Fh, Yd, Yz))
        alias = [x for x in alias if x[0] >= 4. or x[1] >= 1.5]; own_through = self.through(Yd, Yz, R, t); lap('second solution')
        p = (F - t) @ R; r, D, f = self.match(p, -t @ R); inb = np.all((p > self.lo - .01) & (p < self.hi + .01), axis=1); k = D < .003; res = float(1.4826 * np.median(np.abs(r[D < .010])) * 1e3) if (D < .010).any() else np.inf; ax = np.abs(self.N[f[k]]).argmax(1); cnt = [int((ax == i).sum()) for i in range(3)]; une = float(1 - k[inb].mean()) if inb.any() else 1.
        pa = (P - t) @ R; ra, Da, fa = self.match(pa, -t @ R); loc = {}; sy, local = LOCAL[slot]; own = np.array(self.names)[self.own[fa]]; Q = {}
        rest = P[~np.isin(own, [g for g, _ in local.values()])]; rest = rest[np.linspace(0, len(rest) - 1, min(N_REST, len(rest))).astype(int)]
        Rl, tl = self.fit(rest, R, t, (.004, .003, .003, .003))
        (n0, (g0, _)), (n1, (g1, _)), (n2, (g2, _)) = local.items(); Y = {g: self.C[f][1] if f is not None else self.BC[self.names.index(g)][1] for g, f in ((g, self.side_face(g, 1, sy, Rl, tl)) for g in (g1, g2))}; ft = self.side_face(g0, 2, sy, Rl, tl); top = self.C[ft][2] if ft is not None else self.BC[self.names.index(g0)][2]
        loc[n1] = self.read_wall(depth, joints, T_wrist_part, Rl, tl, g1, sy, top); loc[n2] = self.read_wall(depth, joints, T_wrist_part, Rl, tl, g2, sy, top)
        y1 = Y[g1] + (loc[n1]['mm'] * loc[n1]['normal'][1] / 1e3 if loc[n1]['mm'] is not None else 0.); loc[n0] = self.read_shelf(depth, joints, T_wrist_part, Rl, tl, g0, sy, y1, Y[g2])
        lap('gates and local'); mv = dif(T0[:3, :3], T0[:3, 3]); Tr = ih._pose(R, t); Tp = ih._inv(X) @ np.asarray(T_wrist_part, float); ratio = min((x[2] for x in alias if x[2] >= SECOND or x[2] < 1. or x[3] < THROUGH_ALT), default=np.inf)
        names = list(local); sh = loc[n0]; wl = loc[n1] if loc[n1]['mm'] is not None else None; seen = sh['mm'] is not None and wl is not None; rd = [x for x in loc.values() if x['mm'] is not None]
        shift = np.array([0., wl['mm'] * wl['normal'][1] if wl else 0., sh['mm'] * sh['normal'][2] if sh['mm'] is not None else 0.]) / 1e3; Ts = ih._inv(Tp) @ ih._pose(Rl, tl + Rl @ shift)
        rack_bad = [w for w, b in (('second solution', ratio < SECOND), ('seen through', own_through > THROUGH_OWN), ('residual too large', not res <= RES_MAX_MM), ('too much unexplained', une > UNEXPL_MAX), ('a direction is not seen', min(cnt) < MIN_DIR), ('too far from the expected pose', mv[0] > MOVE_MM or mv[1] > MOVE_DEG)) if b]
        bad = rack_bad + [w for w, b in (('slot differs locally from the rack', any(x['mm'] is not None and abs(x['mm']) > LOCAL_MM for x in loc.values())), ('slot face turned', any(abs(x.get(k, 0.)) > TURN_MAX for x in rd for k in ('turn', 'lean'))), ('slot face not one plane', any(x.get('off', 0.) > OUT_MAX for x in rd) or abs(sh.get('bend', 0.)) > BEND_MAX), ('shelf readings disagree', abs(sh.get('agree') or 0.) > AGREE_MAX), ('slot itself not seen', not seen)) if b]
        return dict(out, ok=not bad, rack_ok=not rack_bad, slot='measured' if seen else 'rack only', faces=[k for k in names if loc[k]['mm'] is not None], shelf_source=sh.get('source'), not_measured='position of the near wall (cheek for D01): CAD or survey' if loc[n2]['mm'] is None else None, reason='accepted' if not bad else '; '.join(bad), T_cam_rack=Tr.tolist(), T_part_rack=(ih._inv(Tp) @ Tr).tolist(), T_part_slot=Ts.tolist(), slot_shift_mm=(shift * 1e3).round(3).tolist(), cost_mm=round(best, 4), second=[[round(float(y), 3) for y in x[:2]] + [round(x[2], 2), round(x[3], 4)] for x in alias], through=round(own_through, 5), ratio=round(float(min(ratio, 99.)), 3), ratio_points=round(float(min((x[2] for x in alias), default=99.)), 3), residual_mm=round(res, 4), unexplained=round(une, 4), directions=cnt, local=loc, moved=[round(x, 2) for x in mv])
