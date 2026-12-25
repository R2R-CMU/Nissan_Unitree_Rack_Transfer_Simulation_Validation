"""Later wrist pictures for the replay of run B, RENDERED from the scene of the recorded run (no simulation step: kinematics and rendering only). Evaluation side: reads the true pose of the part.

The replay has no pictures of the waiting point and of the 0.20 m stop. Here they are made: scene.xml and all body poses of the recorded run at the replay's body time, the robot joints of the replay, the held part where it was in
the hand at that time (plus a planted slip), capture and noise functions of the engine. The picture goes the way of a real one (feed of the driver, real wrist fit); the fit never sees the true pose.
What this does not show: the arm is exactly on its target and the body stands still, as in the whole replay."""
import json
from pathlib import Path

import numpy as np

HAND = 'right_wrist_yaw_link'


def pose_error(W, true):
    """(mm, deg) of a part pose in the hand against the true one."""
    D = np.linalg.inv(true) @ W
    return 1e3 * float(np.linalg.norm(W[:3, 3] - true[:3, 3])), float(np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1))))


class Pictures:
    """picture(first, t_body, joints) -> depth picture; the first request gets the recorded one (first), and the rendering is compared with it."""
    CHECK_MM = 0.1      # median difference of the rendered first picture to the recorded one

    def __init__(self, run, seed=0, slip=(0.,) * 6, without_part=False):
        import mujoco as mj
        from . import engine
        self.mj, self.engine, self.run = mj, engine, Path(run)
        self.m = engine.model((self.run / 'scene.xml').read_text()); self.d = mj.MjData(self.m)
        z = np.load(self.run / 'trajectory.npz'); self.times, self.q = z['time'], z['qpos']
        self.slip, self.without_part, self.rng = np.array(slip, float), without_part, np.random.default_rng(seed)
        slot = json.loads((self.run / 'order.json').read_text())['order']['source']
        self.hand, self.part = self.m.body(HAND).id, self.m.body('part_' + slot).id; self.adr = int(self.m.jnt_qposadr[self.m.body_jntadr[self.part]])
        self.renderer, self.n, self.true, self.check, self.errors = None, 0, None, None, []

    def _pose(self, b):
        T = np.eye(4); T[:3, :3], T[:3, 3] = self.d.xmat[b].reshape(3, 3), self.d.xpos[b]; return T

    def _place(self, t_body, joints, slip):
        """Sets the scene; returns the true pose of the part in the hand."""
        m, d, mj = self.m, self.d, self.mj
        k = int(np.argmin(np.abs(self.times - t_body)))
        if abs(self.times[k] - t_body) > 0.05:
            raise ValueError('no recorded body pose at %.3f s' % t_body)
        d.qpos[:] = self.q[k]; mj.mj_kinematics(m, d); W = np.linalg.inv(self._pose(self.hand)) @ self._pose(self.part)
        a = float(np.linalg.norm(slip[3:]))
        if a:
            q, R = np.zeros(4), np.zeros(9); mj.mju_axisAngle2Quat(q, slip[3:] / a, np.radians(a)); mj.mju_quat2Mat(R, q); W[:3, :3] = R.reshape(3, 3) @ W[:3, :3]
        W[:3, 3] += slip[:3] / 1e3
        d.qpos[7:50] = joints; mj.mj_kinematics(m, d); T = self._pose(self.hand) @ W; q = np.zeros(4); mj.mju_mat2Quat(q, T[:3, :3].ravel())
        d.qpos[self.adr:self.adr + 7] = np.r_[T[:3, 3] + (np.array([0, 0, 50.]) if self.without_part and self.n > 1 else 0.), q]; d.qvel[:] = 0
        mj.mj_kinematics(m, d); mj.mj_comPos(m, d); mj.mj_camlight(m, d); return W

    def _shoot(self, shape):
        if self.renderer is None:
            self.renderer = self.mj.Renderer(self.m, height=shape[0], width=shape[1], max_geom=max(5200, self.m.ngeom + 250))      # as the engine
        return self.engine.capture_depth(self.renderer, self.d, 'wrist_cam')[0]

    def picture(self, first, t_body, joints):
        self.n += 1; joints = np.asarray(joints, float)
        if self.n == 1:
            self.true = self._place(t_body, joints, np.zeros(6)); mine = self._shoot(first.shape); ok = (first > 0) & (mine > 0) & (mine < 1.)
            x = 1e3 * (mine - first)[ok]; self.check = dict(median_mm=float(np.median(x)), p90_mm=float(np.percentile(np.abs(x), 90)), pixels=int(ok.sum()))
            if ok.sum() < 1000 or abs(self.check['median_mm']) > self.CHECK_MM:
                raise ValueError('the rendered first picture is not the recorded one: %s' % self.check)
            return first.copy()
        self.true = self._place(t_body, joints, self.slip)
        return self.engine.hold_noise(self._shoot(first.shape), self.rng)

    def watched(self, fit, name):
        """The fit, with its answer compared with the true pose (record only)."""
        def call(*a):
            try:
                W = fit(*a)
            except Exception as e:
                self.errors.append(dict(picture=name, refused=str(e))); raise
            mm, deg = pose_error(np.asarray(W, float), self.true); self.errors.append(dict(picture=name, mm=mm, deg=deg)); return W
        return call
