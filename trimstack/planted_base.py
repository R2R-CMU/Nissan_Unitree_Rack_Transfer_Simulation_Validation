"""Sensor-only pelvis estimate from the planted feet (development; default off; NOTES 39bu).

Inputs per tick, all from the policy side: 12 leg encoders, 3 waist encoders, the pelvis IMU quaternion (wxyz) and
the optional yaw correction from the feet. No plant state, no truth, no xpos or xquat of the pelvis is read here.

Model: the controller's kinematic model, feet as sphere geoms of the ankle-roll bodies (4 spheres per foot). The
contact point of a sphere is its centre minus its radius along the world vertical. Contacts are the spheres whose
lowest point is within CONTACT_TOL of the lowest point of all spheres (the floor is at z = 0 in the estimator).
Each contact sphere is anchored in the world xy at touchdown; while it stays in contact the base xy is the mean of
(anchor - R * sphere_xy) over the anchored contacts. A contact whose residual exceeds SLIP_TOL is treated as slipped:
its anchor is dropped and re-set to the current estimate. z = -(lowest point in base frame, rotated by R). The output
is smoothed by a causal moving average of SMOOTH_N steps.

Units: metres and radians inside; joint vectors in the order of the 12 leg, 3 waist encoders as in the policy log.
"""
import numpy as np
import mujoco as mj

CONTACT_TOL = 0.002      # m: a sphere within this of the lowest point is in contact
SLIP_TOL = 0.003         # m: anchor residual above this is a slip; the anchor is re-set
SMOOTH_N = 5             # causal moving average over this many estimator steps (step = 10 ms)
YAW_GAIN = 0.02          # per step complementary gain of the foot-pair yaw when both feet are anchored
LEG_NAMES = ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint', 'left_ankle_pitch_joint',
             'left_ankle_roll_joint', 'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint', 'right_knee_joint',
             'right_ankle_pitch_joint', 'right_ankle_roll_joint']
WAIST_NAMES = ['waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint']


def _quat_to_R(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw_R(psi):
    c, s = np.cos(psi), np.sin(psi)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


class PlantedBase:
    """Causal estimator. Call step(t, legs12, waist3, imu_quat_wxyz) once per estimator step; returns (x, y, z, yaw) in the
    estimator frame (the frame of the first anchor; the caller aligns it if needed)."""

    def __init__(self, m, yaw_gain=YAW_GAIN, soft_mm=None, share=False):
        """yaw_gain: foot-pair yaw gain (0 disables). soft_mm: None keeps the hard CONTACT_TOL switch; a number gives the
        smooth weight exp(-(h - h_low) / soft_mm) on every sphere. share: weight each foot by its lateral load share
        (DEVELOPMENT, NOTES 39bu amendment 1; the centre of mass uses the model with the arm joints at zero)."""
        self.m = m
        self.yaw_gain = float(yaw_gain)
        self.soft = None if soft_mm is None else float(soft_mm) * 1e-3
        self.share = bool(share)
        self.kin = mj.MjData(m)
        self.pelvis_id = m.body('pelvis').id
        self.jadr = {}
        self.com_kin = mj.MjData(m)
        for n in LEG_NAMES + WAIST_NAMES:
            self.jadr[n] = int(m.jnt_qposadr[m.joint(n).id])
        self.feet = {s: m.body(s + '_ankle_roll_link').id for s in ('left', 'right')}
        self.spheres = {s: [g for g in range(m.ngeom) if m.geom_bodyid[g] == self.feet[s] and m.geom_type[g] == mj.mjtGeom.mjGEOM_SPHERE]
                        for s in self.feet}
        self.radius = {s: np.array([m.geom_size[g, 0] for g in self.spheres[s]]) for s in self.feet}
        self.anchor = {}          # (foot, k) -> world xy anchor
        self.p_xy = np.zeros(2)
        self.p_z = 0.
        self.yaw_off = 0.
        self.hist = []
        self.last = np.zeros(4)
        self.leg_idx = [self.jadr[n] - 7 for n in LEG_NAMES]      # indices into a 43-vector in joint (qpos[7:]) order
        self.waist_idx = [self.jadr[n] - 7 for n in WAIST_NAMES]
        self.slips = 0
        self.steps = 0

    def _sphere_base(self, legs12, waist3):
        """Sphere centres in the base frame (base at origin, identity attitude)."""
        d = self.kin
        d.qpos[:] = 0.
        d.qpos[3] = 1.
        for i, n in enumerate(LEG_NAMES):
            d.qpos[self.jadr[n]] = legs12[i]
        for i, n in enumerate(WAIST_NAMES):
            d.qpos[self.jadr[n]] = waist3[i]
        mj.mj_kinematics(self.m, d)
        return {s: d.geom_xpos[self.spheres[s]].copy() for s in self.feet}

    def _share_R(self, S, R):
        """Right-foot load share from the lateral centre of mass in the pelvis frame (arm joints at zero). R is not used:
        pelvis roll does not enter the share (LIMIT, reviewer finding 2; V3 is registered in this form)."""
        d = self.com_kin
        d.qpos[:] = 0.
        d.qpos[3] = 1.
        for i, n in enumerate(LEG_NAMES):
            d.qpos[self.jadr[n]] = self._legs[i]
        for i, n in enumerate(WAIST_NAMES):
            d.qpos[self.jadr[n]] = self._waist[i]
        mj.mj_kinematics(self.m, d)
        mj.mj_comPos(self.m, d)
        cy = float(d.subtree_com[self.pelvis_id][1])     # pelvis subtree (robot), not the world body (scene mass)
        yL = float(S['left'][:, 1].mean()); yR = float(S['right'][:, 1].mean())
        return float(np.clip((yL - cy) / (yL - yR), 0.0, 1.0))

    def step(self, legs12, waist3, imu_quat):
        self._legs, self._waist = np.asarray(legs12, float), np.asarray(waist3, float)
        S = self._sphere_base(legs12, waist3)
        R = _yaw_R(self.yaw_off) @ _quat_to_R(np.asarray(imu_quat, float))
        # heights of the sphere lowest points in the world with the base at z = 0
        h = {}
        for s in self.feet:
            hs = (S[s] @ R.T)[:, 2] - self.radius[s]
            h[s] = hs
        low = min(h[s].min() for s in self.feet)
        self.p_z = -low
        contacts = {}
        wts = {}
        for s_ in self.feet:
            for k in range(len(h[s_])):
                if self.soft is None:
                    on = h[s_][k] <= low + CONTACT_TOL
                    w = 1.0
                else:
                    w = float(np.exp(-(h[s_][k] - low) / self.soft))
                    on = w > 1e-3
                if on:
                    contacts[(s_, k)] = S[s_][k] @ R.T
                    wts[(s_, k)] = w
        if self.share and contacts:
            f = self._share_R(S, R)
            for key in contacts:
                wts[key] *= (f if key[0] == 'right' else 1.0 - f)
        # xy estimate from the anchored contacts (weighted mean); slip gate per contact
        anchored = [key for key in contacts if key in self.anchor]
        def _mean(keys):
            w = np.array([wts[k] for k in keys]); v = np.array([self.anchor[k] - contacts[k][:2] for k in keys])
            return (w[:, None] * v).sum(0) / max(w.sum(), 1e-12)
        if anchored:
            p = _mean(anchored)
            for key in anchored:
                if np.linalg.norm(self.anchor[key] - contacts[key][:2] - p) > SLIP_TOL:
                    self.slips += 1
                    del self.anchor[key]
            anchored = [key for key in anchored if key in self.anchor]
            p = _mean(anchored) if anchored else self.p_xy
        else:
            p = self.p_xy
        for key in list(self.anchor):
            if key not in contacts:
                del self.anchor[key]
        for key in contacts:
            if key not in self.anchor:
                self.anchor[key] = p + contacts[key][:2]
        self.p_xy = p
        # foot-pair yaw: anchor vector of the two feet against the base-frame vector (both feet anchored)
        feet_anch = {s: [k for k in self.anchor if k[0] == s] for s in self.feet}
        if self.yaw_gain > 0 and all(feet_anch[s] for s in self.feet):
            aL = np.mean([self.anchor[k] for k in feet_anch['left']], 0)
            aR = np.mean([self.anchor[k] for k in feet_anch['right']], 0)
            cL = np.mean([contacts[k][:2] for k in feet_anch['left'] if k in contacts] or [S['left'].mean(0)[:2]], 0)
            cR = np.mean([contacts[k][:2] for k in feet_anch['right'] if k in contacts] or [S['right'].mean(0)[:2]], 0)
            wv = aL - aR
            bv = cL - cR
            err = np.arctan2(wv[1], wv[0]) - np.arctan2(bv[1], bv[0])
            err = (err + np.pi) % (2 * np.pi) - np.pi
            self.yaw_off += self.yaw_gain * err
        self.steps += 1
        out = np.array([self.p_xy[0], self.p_xy[1], self.p_z, self.yaw_off])
        self.hist.append(out)
        lo = max(0, len(self.hist) - SMOOTH_N)
        sm = np.mean(self.hist[lo:], 0)
        self.last = sm
        return sm

    def step_joints(self, q43, imu_quat):
        """Same as step(), with the 43 sensed joint positions in joint (qpos[7:]) order; only the leg and waist encoders are used."""
        q43 = np.asarray(q43, float)
        return self.step(q43[self.leg_idx], q43[self.waist_idx], imu_quat)

    def pose7(self, imu_quat):
        """Base pose from the last estimate: xyz (estimator frame) and wxyz attitude = yaw estimate times the IMU attitude."""
        from scipy.spatial.transform import Rotation
        R = _yaw_R(self.last[3]) @ _quat_to_R(np.asarray(imu_quat, float))
        x = Rotation.from_matrix(R).as_quat()          # xyzw
        return np.array([self.last[0], self.last[1], self.last[2], x[3], x[0], x[1], x[2]])


# Variants registered in NOTES 39bu (amendment 1); the bench option --planted-base takes these names.
PLANTED_VARIANTS = {
    'V0': dict(yaw_gain=0.02, soft_mm=None, share=False),
    'V1': dict(yaw_gain=0.0, soft_mm=None, share=False),
    'V2': dict(yaw_gain=0.0, soft_mm=2.0, share=False),
    'V3': dict(yaw_gain=0.0, soft_mm=2.0, share=True),
}
