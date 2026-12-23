"""Release, withdrawal and placement check after the insertion (variant c). Development label: no launch.

Variant c, from the bench (tmp/pinbench/diag_insert.py, dev/release-phase 0655abdfb):
  1. OPEN: the hand moves from the closed posture to the library open posture (all fingers 1.0) over OPEN_S with a
     smoothstep; the arm and waist stay at the commanded posture. The held part's weight in the feedforward fades with
     (1 - u), and from the first row the part is no longer in the hand: the hold law's part weight is then zero.
  2. WITHDRAW: a straight line of WITHDRAW_LEN_M along WITHDRAW_DIR (reversed insertion), IK per step, stopped when the hand
     front reaches WITHDRAW_STOP_X_M (margin for smoothing); the path is Gaussian-smoothed (sigma rows) and its end must
     reach x <= WITHDRAW_END_X_M. The time law (vmax, amax) is applied by the caller (cand_route_topp in s0_run).
  3. STAND: hold the last withdrawal row for STAND_S.
  4. CHECK: the placement check from permitted sensors only (see placement_check). The truth check stays in evaluation.

Nothing here reads simulator truth. The simulator enters only through callables passed in by the caller (IK, hand front
and the sensors). A row of the hand command is in the motor order of the caller.
"""
import math
import numpy as np

OPEN_S = 0.5                    # finger opening profile length (s)
SETTLE_S = 0.3                  # settle before the opening (bench value)
CHECK_DT = 0.005                # bench tick of the withdrawal rows (s)
# withdrawal direction: pure -x in the RACK frame (the hand moves along the slot axis; the slot is not turned with the
# robot heading). Rack-relative pose as the policy estimates it, not the simulator's world frame (coordinator, C1).
WITHDRAW_DIR = np.array([-1.0, 0.0, 0.0])
WITHDRAW_T_TARGET_S = 6.0       # time law target of the withdrawal (bench: 6.0 s; 3.0 failed planning)
WITHDRAW_LEN_M = 0.25           # straight withdrawal distance along the reversed insertion direction (m)
WITHDRAW_STOP_X_M = -0.108      # stop the line when the hand front reaches this (rack front plane is x = 0; margin 3 mm)
WITHDRAW_END_X_M = -0.10        # the smoothed withdrawal must end at or below this (m)
WITHDRAW_STEPS = 200            # line steps (1.25 mm each)
WITHDRAW_SIGMA_ROWS = 6.0       # Gaussian smoothing of the IK rows (removes the IK kink)
STAND_S = 3.0                   # hold after the withdrawal (s)
# Placement limits. From the bench runs (tmp/pinbench/runs, full-length trajectories insert_c_v1, insert_c_velref_v1,
# err_yawp1, err_ym5, err_yp5): after the opening, the finger joints move 0.118 to 0.120 rad from the closed posture and
# then hold within 0.005 rad (settle span 0 to 0.0043 rad over 8.5 to 16.5 s); the settled open posture has index 0.014 and
# middle 0.131 rad. JOINT_MARGIN_RAD 0.02 and PLACE_HOLD_S 0.3 (the bench's settle hold) follow from that.
# NOT VALIDATED: no bench run records finger torques, and every run with a placement result is released and inside (no
# failed release exists to check a limit against). FINGER_TAU_MAX_NM, SLOT_TOL_M and SLOT_TOL_DEG are therefore None:
# placement_check refuses to decide until they are set from runs that include a held part and an error case.
JOINT_MARGIN_RAD = 0.02         # finger joint margin for 'open' (rad), from the bench settle
FINGER_TAU_MAX_NM = None        # finger torque limit (Nm): NOT VALIDATED (no torque in the bench runs)
PLACE_HOLD_S = 0.3              # placement evidence hold time (s), the bench settle hold
SLOT_TOL_M = None               # slot offset tolerance (m): NOT VALIDATED (take from place_eval bounds with a check)
SLOT_TOL_DEG = None             # slot yaw tolerance (deg): NOT VALIDATED


def finger_torque_estimate(q_cmd, q, qd_cmd, qd, kp, kd, ff):
    """Robot-side finger torque estimate (Nm), the same formula in bench and policy: no torque sensor exists on the hand.
    tau_est = kp (q_cmd - q) + kd (qd_cmd - qd) + ff (gravity feedforward). Sensed inputs: q, qd. Commanded: q_cmd, qd_cmd,
    kp, kd, ff."""
    q_cmd, q, qd_cmd, qd, kp, kd, ff = (np.asarray(v, float) for v in (q_cmd, q, qd_cmd, qd, kp, kd, ff))
    return kp * (q_cmd - q) + kd * (qd_cmd - qd) + ff


def smoothstep(u):
    u = np.clip(np.asarray(u, float), 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def open_rows(close_hand, open_hand, secs=OPEN_S, dt=0.01):
    """Opening profile: rows of hand motor targets and the part-weight fraction (1 - u) per row, from the closed to the open
    posture. Row 0 is the closed posture (u = 0) and the last row is the open posture (u = 1)."""
    close_hand = np.asarray(close_hand, float)
    open_hand = np.asarray(open_hand, float)
    if close_hand.shape != open_hand.shape or close_hand.ndim != 1:
        raise ValueError('open_rows: hand postures must be 1-D and of equal length')
    n = max(1, int(round(float(secs) / float(dt))))
    u = np.arange(n + 1) / float(n)
    ue = smoothstep(u)
    rows = close_hand[None, :] + (open_hand - close_hand)[None, :] * ue[:, None]
    part_w = 1.0 - u
    return rows, part_w


def withdraw_direction_world(R_world_from_rack):
    """WITHDRAW_DIR (rack frame) rotated into the world frame by the rack pose (3x3 matrix). withdraw_path takes the direction
    in the frame of its ik_pose; pass this when the IK works in the world frame."""
    R = np.asarray(R_world_from_rack, float)
    if R.shape != (3, 3):
        raise ValueError('withdraw_direction_world: need a 3x3 rotation')
    d = R @ WITHDRAW_DIR
    return d / np.linalg.norm(d)


def withdraw_path(start_z, direction, ik_pose, hand_front, stop_x=WITHDRAW_STOP_X_M, end_x=WITHDRAW_END_X_M,
                  length=WITHDRAW_LEN_M, steps=WITHDRAW_STEPS, sigma=WITHDRAW_SIGMA_ROWS):
    """Withdrawal rows (arm 7 + waist 1 per row), from the commanded start posture.

    start_z: commanded posture (8: arm 7 and waist), the first row.
    direction: unit vector of the withdrawal (reversed insertion), in the world frame.
    ik_pose(z_prev, pos) -> (z8, q_full): one IK step to a target position from the previous posture; z8 the new posture.
    hand_front(q_full) -> x of the hand front (m).
    Returns (rows (n,8) smoothed, info). Raises ValueError when the line never reaches stop_x, or the smoothed end is not
    at or below end_x (the withdrawal is refused, not clipped)."""
    from scipy.ndimage import gaussian_filter1d
    start_z = np.asarray(start_z, float)
    direction = np.asarray(direction, float)
    direction = direction / np.linalg.norm(direction)
    ys = [start_z.copy()]
    z_prev = start_z.copy()
    fronts = []
    for s in np.linspace(length / steps, length, steps):
        z8, q_full = ik_pose(z_prev, s * direction)
        z_prev = np.asarray(z8, float)
        ys.append(z_prev.copy())
        fx = float(hand_front(q_full))
        fronts.append(fx)
        if fx <= stop_x:
            break
    if not fronts or fronts[-1] > end_x:
        raise ValueError('withdrawal: hand front %.4f m does not reach %.3f m' % (fronts[-1] if fronts else float('nan'), end_x))
    ys = np.asarray(ys, float)
    raw_jump = float(np.abs(np.diff(ys, axis=0)).max())
    ys = gaussian_filter1d(ys, sigma=sigma, axis=0, mode='nearest')
    ys[0] = start_z                                         # start exactly at the commanded posture
    info = dict(rows=int(len(ys)), front_end_raw_m=round(fronts[-1], 4), raw_max_step=round(raw_jump, 5), sigma_rows=sigma)
    return ys, info


def end_check(smoothed_end_front_x, end_x=WITHDRAW_END_X_M):
    """The smoothed end must still be at or below end_x (the caller computes its front from the smoothed posture)."""
    if not math.isfinite(float(smoothed_end_front_x)) or float(smoothed_end_front_x) > end_x:
        raise ValueError('withdrawal (smoothed): hand front %.4f m above %.3f m' % (float(smoothed_end_front_x), end_x))
    return True


def placement_check(finger_q, finger_open_q, finger_tau, slot_offset=None, slot_yaw_deg=None, hold_ok_s=0.0,
                    place_hold_s=PLACE_HOLD_S):
    """Placed = the part is no longer in the hand AND it is seen in the slot. Permitted sensors only:
    - finger_q, finger_open_q: finger joint positions and the open targets (encoders, commanded posture);
    - finger_tau: finger torques (Nm); no part in the hand means every finger is near its open posture and carries no load;
    - slot_offset, slot_yaw_deg: the part's pose in the slot from the rack (or head) camera, or None when not seen;
    - hold_ok_s: how long the evidence has held (the caller counts it in ticks).
    Returns (placed, reason, detail): placed True or False, or None when the limits are not validated (not decided).
    The truth check is NOT here."""
    finger_q = np.asarray(finger_q, float)
    finger_open_q = np.asarray(finger_open_q, float)
    finger_tau = np.asarray(finger_tau, float)
    if finger_q.shape != finger_open_q.shape or finger_q.shape != finger_tau.shape:
        raise ValueError('placement_check: finger arrays must match')
    if FINGER_TAU_MAX_NM is None or SLOT_TOL_M is None or SLOT_TOL_DEG is None:
        return None, 'placement limits not validated (torque, slot): no placement decision', {}   # None = not decided
    err = float(np.max(np.abs(finger_q - finger_open_q)))
    load = float(np.max(np.abs(finger_tau)))
    hand_open = err <= JOINT_MARGIN_RAD and load <= FINGER_TAU_MAX_NM
    detail = dict(finger_err_rad=round(err, 4), finger_tau_max_nm=round(load, 3), hand_open=bool(hand_open),
                  slot_offset_m=None if slot_offset is None else round(float(slot_offset), 4),
                  slot_yaw_deg=None if slot_yaw_deg is None else round(float(slot_yaw_deg), 2),
                  hold_ok_s=round(float(hold_ok_s), 3))
    if not hand_open:
        return False, 'part may still be in the hand (finger error %.3f rad, torque %.2f Nm)' % (err, load), detail
    if slot_offset is None or slot_yaw_deg is None:
        return False, 'the slot is not seen by the camera', detail
    in_slot = abs(float(slot_offset)) <= SLOT_TOL_M and abs(float(slot_yaw_deg)) <= SLOT_TOL_DEG
    if not in_slot:
        return False, 'part seen outside the slot tolerance (offset %.4f m, yaw %.2f deg)' % (slot_offset, slot_yaw_deg), detail
    if hold_ok_s < place_hold_s:
        return False, 'evidence held %.2f s, need %.2f s' % (hold_ok_s, place_hold_s), detail
    return True, 'placed: hand open, part in the slot for %.2f s' % hold_ok_s, detail


PHASES = ('open', 'withdraw', 'stand', 'check', 'done')


class ReleaseSequence:
    """Phase timing of the release. The caller drives it with the time since the insertion ended and the hand and withdrawal
    rows (open_rows and withdraw_path); the sequence says which phase applies and the part weight the hold law may use:
    1.0 while the part is in the hand, fading during the opening, 0.0 from the first opening row onward (part_kg 0)."""

    def __init__(self, open_secs=OPEN_S, stand_s=STAND_S):
        self.open_secs = float(open_secs)
        self.stand_s = float(stand_s)
        self.t0 = None
        self.phase = 'open'
        self.withdraw_secs = 0.0

    def start(self, t):
        self.t0 = float(t)
        self.phase = 'open'

    def part_weight(self, t):
        """Part weight for the hold law at time t: 1 before the opening, (1 - u) during it, 0 after it."""
        if self.t0 is None or t < self.t0:
            return 1.0
        u = min(1.0, (float(t) - self.t0) / self.open_secs)
        return 1.0 - u

    def advance(self, t, check_ready=None):
        """Phase at time t. The withdrawal duration comes from set_withdraw (the time law of the withdrawal rows). check_ready:
        True once the placement check has a result; before that the phase stays 'check'."""
        if self.t0 is None:
            raise RuntimeError('ReleaseSequence.start was not called')
        t = float(t)
        t_w = self.t0 + self.open_secs
        t_s = t_w + self.withdraw_secs
        t_c = t_s + self.stand_s
        if t < t_w:
            self.phase = 'open'
        elif t < t_s:
            self.phase = 'withdraw'
        elif t < t_c:
            self.phase = 'stand'
        elif not check_ready:
            self.phase = 'check'
        else:
            self.phase = 'done'
        return self.phase

    def set_withdraw(self, secs):
        self.withdraw_secs = float(secs)
