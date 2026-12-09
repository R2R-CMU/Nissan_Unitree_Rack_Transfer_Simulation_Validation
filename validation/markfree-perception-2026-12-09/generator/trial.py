"""One dynamic close / lift / extract trial in the hand rig, with the rack and the part resting in its pocket.

Timeline (s; motion shapes follow physics.py _move_hand, smoothstep profiles):
  0.00-0.40  part settles at its perturbed seat; hand held at the nominal pre pose
  0.40-1.55  reach_pre: hand to the pre pose of the OBSERVED pick (observed = settled part pose; plus pick error)
  1.55-3.05  enter: +x by .175 at +.048 (the travel the recorded runs took)
  3.05-4.25  reach: straight line to pick
  4.25-5.50  close: closure ramp .6 s, then hold; grasp reference taken at 5.50
  5.50-6.50  lift +.041 z (hand targets from the close pose)
  6.50-9.10  extract -.29 x, +.042 z (2.6 s)
Pass: the part is lifted by >= 20 mm at the lift end, has moved >= 250 mm in -x at the end, and from 5.50 to the end the
part stays within 10 mm and 10 deg of its grasp-time pose in the hand frame (slip)."""
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
import rig as RG
import scene as S

T_SETTLE, T_REACH_PRE, T_ENTER, T_REACH, T_CLOSE, T_LIFT, T_EXTRACT = .40, 1.55, 3.05, 4.25, 5.50, 6.50, 9.10
T_CLOSE_START = T_REACH                 # closing starts when the reach ends (physics.py: reach -> close)
CLOSE_RAMP = .6
DT = RG.TIMESTEP

def smooth_move(p0, p1, t, t0, dur):
    u = RG.smoothstep((t - t0) / dur)
    return p0 + (p1 - p0) * u

class Dyn:
    def __init__(self, part):
        self.part = part
        self.rig = RG.Rig(part, dynamic=True, margin=0.)
        m = self.rig.m
        self.mocap = m.body('target').mocapid[0]
        pb = m.body(part).id
        self.pq = m.jnt_qposadr[m.body_jntadr[pb]]
        self.seat_pos, self.seat_yaw = S.seat_pose(part)

    def run(self, entry, pert):
        """entry: dict(shut (7), gain, site (3, part frame), wrist (3x3 part frame)); pert: dict(dx, dy, dyaw, e)."""
        r = self.rig; m, d = r.m, r.d
        g = float(entry['gain']); KP, KD = 4.2 * g, .052 * np.sqrt(g)
        shut = np.asarray(entry['shut'], float)
        site_p = np.asarray(entry['site'], float); Wp = np.asarray(entry['wrist'], float)
        mujoco.mj_resetData(m, d)
        # perturbed seat (true part pose); observation = settled pose
        yaw0 = self.seat_yaw + pert['dyaw']
        pos0 = self.seat_pos + np.array([pert['dx'], pert['dy'], 0.])
        Rz0 = Rot.from_euler('z', yaw0).as_matrix()
        d.qpos[self.pq:self.pq + 3] = pos0
        d.qpos[self.pq + 3:self.pq + 7] = RG.quat_wxyz(Rz0)
        # nominal pre pose (before observation): the seat pick
        pick_nom = self.seat_pos + Rot.from_euler('z', self.seat_yaw).as_matrix() @ site_p
        Rn = Rot.from_euler('z', self.seat_yaw).as_matrix() @ Wp
        hand_start = pick_nom + np.array([-RG.APPROACH, 0, RG.PRE_Z])
        R_init = Rn
        Q0 = np.zeros(7)
        r.set_hand(R_init, r.wrist_for_site(R_init, hand_start), Q0)
        d.mocap_pos[self.mocap] = r.wrist_for_site(R_init, hand_start)
        d.mocap_quat[self.mocap] = RG.quat_wxyz(R_init)
        mujoco.mj_forward(m, d)
        # settle the part with the hand parked
        n_settle = int(round(T_SETTLE / DT))
        for _ in range(n_settle):
            mujoco.mj_step(m, d)
        obs_pos = d.xpos[m.body(self.part).id].copy()
        obs_R = d.xmat[m.body(self.part).id].reshape(3, 3).copy()
        obs_yaw = np.arctan2(obs_R[1, 0], obs_R[0, 0])
        Rz = Rot.from_euler('z', obs_yaw).as_matrix()
        err = pert['e']
        pick = obs_pos + Rz @ site_p + err                 # the pipeline's pick: observed origin + R @ offset (+ error)
        Rw = Rz @ Wp                                        # wrist rotation, held for the whole motion
        pre = pick + np.array([-RG.APPROACH, 0, RG.PRE_Z])
        enter_end = pick + np.array([-RG.APPROACH + .175, 0, RG.PRE_Z])
        def wrist(p):
            return r.wrist_for_site(Rw, p)
        grasp = None; ref = None
        t = 0.; steps = int(round(T_EXTRACT / DT))
        z_obs = obs_pos[2]; x_obs = obs_pos[0]
        max_dp = 0.; max_dr = 0.
        lifted_ok = False; lift_done = False
        hand_body = m.body('hand').id
        pidx = m.body(self.part).id
        for k in range(steps + 1):
            t = k * DT
            # closure: ramp from the start of 'close' (4.25 s) over CLOSE_RAMP, then hold
            cl = RG.smoothstep((t - T_CLOSE_START) / CLOSE_RAMP) if t >= T_CLOSE_START else 0.
            # hand target (tool site): pre-pose hold, reach_pre, enter, reach, close (hold), lift, extract
            if t < T_SETTLE:
                site_t = hand_start
            elif t < T_REACH_PRE:
                site_t = smooth_move(hand_start, pre, t, T_SETTLE, T_REACH_PRE - T_SETTLE)
            elif t < T_ENTER:
                site_t = smooth_move(pre, enter_end, t, T_REACH_PRE, T_ENTER - T_REACH_PRE)
            elif t < T_REACH:
                site_t = smooth_move(enter_end, pick, t, T_ENTER, T_REACH - T_ENTER)
            elif t < T_CLOSE:
                site_t = pick
            elif t < T_LIFT:
                site_t = smooth_move(pick, pick + np.array([0, 0, .041]), t, T_CLOSE, T_LIFT - T_CLOSE)
            else:
                site_t = smooth_move(pick + np.array([0, 0, .041]), pick + np.array([-.29, 0, .042]),
                                     t, T_LIFT, T_EXTRACT - T_LIFT)
            d.mocap_pos[self.mocap] = wrist(site_t)
            d.mocap_quat[self.mocap] = RG.quat_wxyz(Rw)
            # finger PD (pipeline gains): tau = kp (cl*shut - q) - kd qd, clipped to the motor limits
            q = d.qpos[r.fq]; qd = d.qvel[r.fv]
            tau = KP * (cl * shut - q) - KD * qd
            d.ctrl[r.fa] = np.clip(tau, -r.lim, r.lim)
            mujoco.mj_step(m, d)
            if ref is None and t >= T_CLOSE - DT / 2:
                # grasp reference: part pose in the hand frame at the end of closing
                ref = self._rel(hand_body, pidx)
                if ref is None:
                    break
            if t >= T_LIFT and not lift_done:
                lift_done = True
                lifted_ok = (d.xpos[pidx][2] - z_obs) >= .02
            if ref is not None:
                cur = self._rel(hand_body, pidx)
                dp = np.linalg.norm(cur[0] - ref[0])
                dr = np.degrees(np.linalg.norm(Rot.from_matrix(ref[1].T @ cur[1]).as_rotvec()))
                max_dp = max(max_dp, dp); max_dr = max(max_dr, dr)
        extracted = (d.xpos[pidx][0] - x_obs) <= -.25
        ok = bool(lifted_ok and extracted and max_dp <= .010 and max_dr <= 10.)
        return dict(ok=ok, lifted=bool(lifted_ok), extracted=bool(extracted), slip_mm=round(1000 * max_dp, 2),
                    rot_deg=round(max_dr, 2), dx_mm=round(1000 * (d.xpos[pidx][0] - x_obs), 1),
                    dz_mm=round(1000 * (d.xpos[pidx][2] - z_obs), 1))

    def _rel(self, hand_body, pidx):
        d = self.rig.d
        Rh = d.xmat[hand_body].reshape(3, 3); ph = d.xpos[hand_body]
        Rp = d.xmat[pidx].reshape(3, 3); pp = d.xpos[pidx]
        return (Rh.T @ (pp - ph), Rh.T @ Rp)
