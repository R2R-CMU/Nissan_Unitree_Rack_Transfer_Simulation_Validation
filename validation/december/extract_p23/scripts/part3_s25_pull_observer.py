"""v4 pull observer (algebraic form, coordinator 23 Dec):
   r = K * ( M (v(t) - v(t0)) - integral_t0^t (S + r) dt ),  K = 1/tau,  t0 = pull start
   S = sum of the horizontal (x) foot forces from the leg torques: lam = J_foot^-T (b_leg - tau_leg), b from gravity (rne, qvel = 0).
   v = centre-of-mass velocity from the joint angles, the IMU attitude and the base pose (bench: simulator truth, labelled) (finite difference, 1 ms).
   tau_lp: 0.15 s (0.3 s if the loop check needs it). Offset of S removed by a tare: mean of S over the 0.5 s before t0.
   Output limited to 0..8 N only at the output, not inside the integral (no wind-up). No simulator friction value is used (the base pose in the bench is truth, labelled)."""
import numpy as np
import mujoco as mj

FOOT = {'L': 'left_ankle_roll_link', 'R': 'right_ankle_roll_link'}
LEG = {'L': ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint'],
       'R': ['right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint']}


class PullObserver:
    def __init__(self, model, tau_lp=0.15, dt=0.001, t_tare=0.5, cap=(0.0, 8.0)):
        self.m = model; self.d = mj.MjData(model); self.dt = dt; self.K = 1.0 / tau_lp
        root = model.body('pelvis').id
        sub = [b for b in range(model.nbody) if self._in_subtree(model, b, root)]
        self.M = float(np.sum(model.body_mass[sub])); self.root = root; self.t_tare = t_tare; self.cap = cap
        self.dofs = {s: [model.joint(n).dofadr[0] for n in LEG[s]] for s in 'LR'}
        self.bid = {s: model.body(FOOT[s]).id for s in 'LR'}
        self.hist = []; self.v0 = None; self.I = 0.0; self.r = 0.0; self.Stare = None; self.prev_com = None

    @staticmethod
    def _in_subtree(model, b, root):
        while b != 0:
            if b == root: return True
            b = model.body_parentid[b]
        return b == root

    def _kin(self, qfull):
        d = self.d; d.qpos[:] = qfull; d.qvel[:] = 0
        mj.mj_kinematics(self.m, d); mj.mj_comPos(self.m, d)
        return d

    def S_and_com(self, qfull, tau12):
        d = self._kin(qfull)
        b = np.zeros(self.m.nv); mj.mj_rne(self.m, d, 0, b)
        S = 0.0
        for k, s in enumerate('LR'):
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv)); mj.mj_jacBody(self.m, d, jp, jr, self.bid[s])
            J = np.vstack([jp, jr])[:, self.dofs[s]]
            lam = np.linalg.solve(J.T, b[self.dofs[s]] - tau12[6 * k:6 * k + 6])
            S += lam[0]
        return S, np.array(d.subtree_com[self.root], float)     # robot COM only (pelvis subtree)

    def step(self, t, t_pull0, qfull, tau12):
        """Call every control step (dt). Returns the pull force for the law (0..8 N); 0 before the pull starts."""
        S, com = self.S_and_com(qfull, tau12)
        vx = 0.0 if self.prev_com is None else (com[0] - self.prev_com[0]) / self.dt
        self.prev_com = com
        if t < t_pull0 - self.t_tare:
            return 0.0
        if t < t_pull0:
            self.hist.append(S); return 0.0                               # tare window: offset of S
        if self.Stare is None:
            self.Stare = float(np.mean(self.hist)); self.v0 = vx; self.I = 0.0; self.r = 0.0
        Sc = S - self.Stare                                               # tare-corrected horizontal foot force sum
        self.r = self.K * (self.M * (vx - self.v0) - self.I)              # algebraic observer, v(t) - v(t0)
        self.I += (Sc + self.r) * self.dt                                 # integral of S + r (no clipping inside)
        return float(np.clip(self.r, self.cap[0], self.cap[1]))          # limit only at the output
