"""Feet-flat gate for the insert take-over (S0-16, coordinator item 1).

From the leg encoders and the IMU attitude only (no simulator truth): the ankle bodies and the collision geoms of both feet
are placed by forward kinematics with the pelvis at the IMU attitude. Per foot the sole plane is fitted to the lowest contact
points (sphere bottoms, mesh vertices within PLANE_BAND_M of the lowest one). Flat means: each sole tilted less than TILT_DEG
against the floor (world z), the two soles tilted less than TILT_DEG against each other, and the two lowest sole points within
DZ_M of each other. The take-over waits until flat has held for HOLD_S (the joint rate and drift test is the existing quiet check)
and fails after WAIT_S.
"""
import numpy as np
import mujoco

FEET = ('left_ankle_roll_link', 'right_ankle_roll_link')
TILT_DEG = 0.5
DZ_M = 0.001
HOLD_S = 0.2
WAIT_S = 4.0
PLANE_BAND_M = 0.004
GEOM_SPHERE = 2
GEOM_MESH = 7


class FootFlat:
    def __init__(self, model):
        self.m = model
        self.d = mujoco.MjData(model)
        self.bids = [model.body(n).id for n in FEET]

    def _foot_points(self, bid):
        m, d = self.m, self.d
        pts = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != bid or m.geom_contype[g] == 0:
                continue
            R = d.geom_xmat[g].reshape(3, 3); c = np.asarray(d.geom_xpos[g], float)
            if m.geom_type[g] == GEOM_SPHERE:
                p = c.copy(); p[2] -= float(m.geom_size[g][0]); pts.append(p[None])
            elif m.geom_type[g] == GEOM_MESH:
                a = m.mesh_vertadr[m.geom_dataid[g]]; n = m.mesh_vertnum[m.geom_dataid[g]]
                pts.append(m.mesh_vert[a:a + n] @ R.T + c)
            else:
                raise ValueError('feet-flat gate: collision geom type %d not handled' % int(m.geom_type[g]))
        return np.vstack(pts)

    def metrics(self, joints43, imu_quat):
        """Per foot tilt (deg) against world z, the tilt between the feet (deg) and the height difference of the lowest points (mm)."""
        d = self.d
        q = np.asarray(imu_quat, float); q = q / np.linalg.norm(q)
        d.qpos[:] = 0.0
        d.qpos[3:7] = q
        d.qpos[7:50] = np.asarray(joints43, float)
        mujoco.mj_kinematics(self.m, d)
        normals, lows = [], []
        for bid in self.bids:
            P = self._foot_points(bid)
            zmin = float(P[:, 2].min())
            low = P[P[:, 2] <= zmin + PLANE_BAND_M]
            if len(low) < 3:
                normals.append(None); lows.append(zmin); continue
            c = low.mean(axis=0)
            n = np.linalg.svd(low - c)[2][-1]
            if n[2] < 0:
                n = -n
            normals.append(n); lows.append(zmin)

        def tilt(n):
            return 90.0 if n is None else float(np.degrees(np.arccos(np.clip(abs(n[2]), -1.0, 1.0))))
        tl, tr = tilt(normals[0]), tilt(normals[1])
        between = 90.0 if (normals[0] is None or normals[1] is None) else float(np.degrees(np.arccos(np.clip(abs(float(np.dot(normals[0], normals[1]))), -1.0, 1.0))))
        return dict(tilt_left_deg=tl, tilt_right_deg=tr, between_deg=between, dz_mm=1e3 * (lows[0] - lows[1]))

    def flat(self, joints43, imu_quat):
        met = self.metrics(joints43, imu_quat)
        ok = max(met['tilt_left_deg'], met['tilt_right_deg'], met['between_deg']) < TILT_DEG and abs(met['dz_mm']) < 1e3 * DZ_M
        return bool(ok), met
