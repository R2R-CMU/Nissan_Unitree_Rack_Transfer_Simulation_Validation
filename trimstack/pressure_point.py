"""Policy-side foot pressure point from the quasi-static wrench (S0-15 point 1; evaluation on case 2-r2 in the job tmp folder).

Inputs (policy only): leg joint encoders (43 joints), IMU attitude (wxyz), applied leg torques (the motor controller's command;
an assumption for hardware, not a measurement). Per leg, with J the 6x6 Jacobian of the ankle roll body origin wrt the leg dofs and
g the gravity torques (zero velocity, pelvis at the origin: gravity torques depend only on the attitude):
    W = -inv(J^T) (tau - g)     (F, M) on the foot at its origin, world frame
Pressure point in foot axes relative to the ankle origin: (-(My + pz Fx)/Fz, (Mx - pz Fy)/Fz), pz = ankle height above the sole.
Edge margin: distance (m) from the pressure point to the nearest edge of the foot's contact hull (foot-frame support points).
Trigger (move monitor): margin below MARGIN_M for TRIGGER_S seconds freezes the reference; the run stops only if it stays for
STOP_S more.
"""
import numpy as np
import mujoco
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot

FOOT = ('left_ankle_roll_link', 'right_ankle_roll_link')
LEG = (('left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint'),
       ('right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint'))
LEG_ACT = ((0, 1, 2, 3, 4, 5), (6, 7, 8, 9, 10, 11))      # leg actuators in the 43-command vector (g1 order)
PZ = 0.03                       # ankle roll origin height above the sole (m)
MARGIN_M = 0.005                # trigger: pressure point closer than this to the edge
TRIGGER_S = 0.030
STOP_S = 0.300
LOAD_MIN_N = 20.0             # a foot with less load has no pressure point (margin NaN, ignored by the trigger)


def _foot_support_points(m, bid):
    pts = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != bid or m.geom_contype[g] == 0:
            continue
        q = m.geom_quat[g]
        R = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        if m.geom_type[g] == 7:
            a = m.mesh_vertadr[m.geom_dataid[g]]; n = m.mesh_vertnum[m.geom_dataid[g]]
            pts.append(m.mesh_vert[a:a + n] @ R.T + m.geom_pos[g])
        else:
            pts.append(m.geom_pos[g][None])
    return np.vstack(pts)[:, :2]


class PressureEstimator:
    def __init__(self, model):
        self.m = model
        self.d = mujoco.MjData(model)
        self.bid = [model.body(n).id for n in FOOT]
        self.dofs = [np.array([model.joint(n).dofadr[0] for n in LEG[f]]) for f in (0, 1)]
        self.qadr = [np.array([model.joint(n).qposadr[0] for n in LEG[f]]) for f in (0, 1)]
        self.hull = []
        for f in (0, 1):
            self.hull.append(ConvexHull(_foot_support_points(model, self.bid[f])).equations)

    def estimate(self, joints43, imu_quat, tau43):
        """Per foot: dict(Fz, px, py, margin) in the foot frame relative to the ankle origin, margin in metres."""
        d = self.d
        d.qpos[:] = 0.0
        d.qpos[3:7] = np.asarray(imu_quat, float)            # attitude only: gravity torques and Jacobians do not depend on position
        d.qpos[7:7 + 43] = np.asarray(joints43, float)
        d.qpos[2] = 0.0
        d.qvel[:] = 0.0
        mujoco.mj_kinematics(self.m, d)                # no collision pass (feet may be below the floor in a test model)
        mujoco.mj_comPos(self.m, d)
        g = np.zeros(self.m.nv)
        mujoco.mj_rne(self.m, d, 0, g)                 # gravity torques at zero velocity
        out = []
        for f in (0, 1):
            jacp = np.zeros((3, self.m.nv)); jacr = np.zeros((3, self.m.nv))
            mujoco.mj_jacBody(self.m, d, jacp, jacr, self.bid[f])
            J = np.vstack([jacp, jacr])[:, self.dofs[f]]
            W = -np.linalg.solve(J.T, np.asarray(tau43, float)[list(LEG_ACT[f])] - g[self.dofs[f]])
            R = d.xmat[self.bid[f]].reshape(3, 3)
            F = R.T @ W[:3]; M = R.T @ W[3:]
            Fz = F[2]
            if Fz < LOAD_MIN_N:
                out.append(dict(Fz=float(Fz), px=np.nan, py=np.nan, margin=np.nan))   # unloaded foot: no pressure point
                continue
            px = -(M[1] + PZ * F[0]) / Fz
            py = (M[0] - PZ * F[1]) / Fz
            eq = self.hull[f]
            margin = float(np.min(-(eq[:, 0] * px + eq[:, 1] * py + eq[:, 2])))
            out.append(dict(Fz=float(Fz), px=float(px), py=float(py), margin=margin))
        return out


class EdgeTrigger:
    """Two-stage trigger on the per-foot margin: freeze after TRIGGER_S below MARGIN_M; stop after STOP_S more below it."""
    def __init__(self):
        self.t_in = None; self.t_stop = None; self.frozen_at = None; self.stop = False

    def update(self, t, feet):
        below = any(np.isfinite(f['margin']) and f['margin'] < MARGIN_M for f in feet)
        if not below:
            self.t_in = None
            return 'ok'
        if self.t_in is None:
            self.t_in = t
        if self.frozen_at is None and t - self.t_in >= TRIGGER_S - 1e-12:
            self.frozen_at = t
            return 'freeze'
        if self.frozen_at is not None and t - self.t_in >= TRIGGER_S + STOP_S - 1e-12:
            self.stop = True
            return 'stop'
        return 'ok'
