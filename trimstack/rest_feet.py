"""Rest pose from the feet gate (additive port of the rest-pose branch, dev/rest-pose-s16 f2eac96fa).

Nothing in navigation.py, locomotion.py or carry.py is changed. The rest-pose fit with a K argument is provided here under new
names (rack_front_k, rack_front_gap_k, _body_points_k: copies of the rest-pose branch bodies, identifiers renamed only; the last two
also take the base height that the height window of the edge points is measured from, 0 as before: edge_base_z in rack_front_gap_k,
handed on to _body_points_k as base_z; see TRIM_REST_EDGE_WINDOW).

transit_rest_fit(...) is the transit branch of the carry's rest fit (Carry._fit_q with dest None), without the TRIM_REST_PLAUS check.
RestFromFeetGate starts RestPose at the feet gate and reports the accepted pose record or 'not measured', one call per tick.
"""
import math

import mujoco as mj
import numpy as np

from .carry import DEST_FIT_IMU_YAW, dest_fit_attitude
from .motion import _model as _approach_model
from .navigation import DEST_POST, GAP_HI, gap_edge
from . import rest_pose as RP
from .rest_pose import POST_EDGE_Y, RestPose, STATUS_NOT_MEASURED, require_yaw_flag
from .transfer_place import PLACE_BASE_Z, imu_roll_pitch
from .unloaded_dock import plane_band
from .vision import intrinsics


def rack_front_k(m, d, depth, last_range, heading_bias, noise_spec=None, trace=None, pooled=None, K=None):
    """Find the vertical shelf fronts and the outer edge of the post.

    Camera rays are projected into a level frame using the current encoder pose
    and integrated gyroscope. A narrow line vote allows initial heading error.
    The observed front plane is x=0 in rack coordinates.
    noise_spec=None is the legacy fixed-band path. With a spec, every plane band is max(legacy, k*sigma_nominal(z)),
    and z is each pixel's observed depth. The heading vote is unchanged.
    """
    mj.mj_kinematics(m,d)
    mj.mj_camlight(m,d)
    camera = d.cam("g1_head_rgb")
    K = intrinsics(depth.shape) if K is None else K     # K: optional, for a decimated frame (full-image K divided by the step)
    if pooled is None:
        v,u = np.nonzero((depth > .15) & (depth < 3.))
        z = depth[v,u]
        P = np.column_stack(((u-K[0,2])*z/K[0,0],(K[1,2]-v)*z/K[1,1],-z))
        P = P @ camera.xmat.reshape(3,3).T + camera.xpos
    else:
        P, z = pooled      # --point-pool (navigation._pooled_fit): points already in this view's frame, with observed depths
    # Relative to pelvis. Remove floor, distant cells and probable self returns.
    ok = (P[:,2]>-.50) & (P[:,2]<.47) & (P[:,1]<.28) & (P[:,1]>-.79)
    ok &= (abs(P[:,0]-last_range)<.23) & (P[:,0]>.18)
    Q = P[ok, :2]
    if trace is not None:   # diagnostic recorder only (NAV_STARTCHECK_LOG); no effect on the fit
        trace.update(n_valid=int(len(z)), n_band=int(ok.sum()), seed_range=float(last_range),
                     cam_fwd_z_deg=float(np.degrees(np.arcsin(np.clip(-camera.xmat.reshape(3, 3)[2, 2], -1., 1.)))))
    if len(Q) < 180:
        if trace is not None:
            trace['gate'] = 'points'
        return None
    zQ = z[ok]
    f_px = K[0,0]
    step = max(1,len(Q)//5000)
    S = Q[::step]
    zS = zQ[::step]
    best = (-1,None,None)
    # The heading vote uses the legacy 3.3 mm bins for both paths: noise-aware bands apply to the plane fits only.
    for a in np.linspace(heading_bias-.105,heading_bias+.105,29):
        x = S[:,0]*np.cos(a)-S[:,1]*np.sin(a)
        votes = np.bincount(np.clip(np.rint(300*x).astype(int),0,750),minlength=751)
        k = int(np.argmax(votes))
        if votes[k]>best[0]:
            best = (votes[k],a,k/300.)
    votes,a,b=best
    if trace is not None:
        trace.update(n_S=int(len(S)), votes=int(votes), vote_a=None if a is None else float(a), vote_b=None if b is None else float(b))
    if votes < 90:
        if trace is not None:
            trace['gate'] = 'vote'
        return None
    for width in (.005,.0025,.002):
        mask = np.abs(S[:,0]*np.cos(a)-S[:,1]*np.sin(a)-b) < plane_band(zS, f_px, noise_spec, width)
        group = S[mask]
        if trace is not None:
            trace.setdefault('groups', []).append(dict(width=width, n=int(len(group)),
                                                       ptp=None if len(group) == 0 else float(np.ptp(group[:,1]))))
        if len(group)<80 or np.ptp(group[:,1])<.11:
            if trace is not None:
                trace['gate'] = 'group_%g' % width
            return None
        slope, inter = np.polyfit(group[:,1],group[:,0],1)
        a=np.arctan(slope)
        b=float(inter*np.cos(a))
    mask = np.abs(Q[:,0]*np.cos(a)-Q[:,1]*np.sin(a)-b) < plane_band(zQ, f_px, noise_spec, .0025)
    edge = Q[mask,0]*np.sin(a)+Q[mask,1]*np.cos(a)
    if trace is not None:
        trace.update(gate='ok', n_edge=int(len(edge)), fit_a=float(a), fit_b=float(b))
    return b,float(a),float(np.percentile(edge,99.9)),len(edge)


def rack_front_gap_k(m, d, depth, last_range, heading_bias, hi=GAP_HI, min_group_m=0., noise_spec=None, trace=None, pooled=None, K=None, edge_base_z=0.):
    """Distance and heading from unloaded_dock.rack_front_k, with the lateral edge taken at the gap.

    Both racks share the x=0 front plane, so rack_front_k's 99.9th-percentile edge can pick up the other
    rack when it falls inside the window. rack_front_k itself is not modified. Returns
    (distance, heading, edge, n, info) or None. edge_base_z: the height that the window of the edge points is measured from, for these points only. 0 is the window as it always was: relative to the
    pelvis only where the base of the view d is at height 0 (the final dock). Other views have the base higher and the window is then above the floor: walk and aisle at skill.height, the carry's fits at PLACE_BASE_Z.
    """
    rf = None if trace is None else {}
    hit = rack_front_k(m, d, depth, last_range, heading_bias, noise_spec=noise_spec, trace=rf, pooled=pooled, K=K)
    if trace is not None:
        trace['rf'] = rf
    if hit is None:
        return None
    b, a = float(hit[0]), float(hit[1])
    Q, zQ = _body_points_k(d, depth, last_range, pooled=pooled, K=K, base_z=edge_base_z)
    f_px = (intrinsics(depth.shape) if K is None else K)[0, 0]
    mask = np.abs(Q[:, 0] * np.cos(a) - Q[:, 1] * np.sin(a) - b) < plane_band(zQ, f_px, noise_spec, .0025)
    e = Q[mask, 0] * np.sin(a) + Q[mask, 1] * np.cos(a)
    gt = None if trace is None else {}
    edge, info = gap_edge(e, hi, min_group_m, trace=gt)
    if trace is not None:
        gt['info'] = info
        trace['gap'] = gt
    if edge is None:
        return None
    return b, a, edge, int(e.size), info


def _body_points_k(d, depth, last_range, pooled=None, K=None, base_z=0.):
    """Front-plane candidate points (pelvis frame) and their observed depths: the projection and gate of unloaded_dock.rack_front_k.
    The height window is measured from base_z: relative to the pelvis when base_z is the height of the base in this view, otherwise from height 0 of the view (0: the window as it always was)."""
    K = intrinsics(depth.shape) if K is None else K
    if pooled is None:
        camera = d.cam('g1_head_rgb')
        v, u = np.nonzero((depth > .15) & (depth < 3.))
        z = depth[v, u]
        P = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
        P = P @ camera.xmat.reshape(3, 3).T + camera.xpos
    else:
        P, z = pooled      # --point-pool: the same points rack_front_k fitted, in the reference view's frame
    h = P[:, 2] - base_z
    ok = (h > -.50) & (h < .47) & (P[:, 1] < .28) & (P[:, 1] > -.79)
    ok &= (abs(P[:, 0] - last_range) < .23) & (P[:, 0] > .18)
    return P[ok, :2], z[ok]


def transit_rest_fit(depth, joints, q, b, root, noise_spec=None, model=None, flag_yaw=None):
    """Transit rest fit: (range, heading_rad, lateral) or None. Same arithmetic as Carry._fit_q with dest None: the start range is
    the seed b (the policy odometry range), the post edge comes from the rack model, the decimated frame uses the full-image
    intrinsics divided by the step. TRIM_REST_EDGE_WINDOW=pelvis (rest_pose.EDGE_WINDOW): the points of the edge are taken from -0.50 to 0.47 m
    relative to the pelvis, which stands at PLACE_BASE_Z here, not above the floor; range and heading do not change. flag_yaw defaults to TRIM_DEST_FIT_IMU_YAW (must be 1: the yaw is seeded from q)."""
    flag = DEST_FIT_IMU_YAW if flag_yaw is None else bool(flag_yaw)
    require_yaw_flag(flag)
    if b is None:
        return None
    m = model if model is not None else _approach_model(root)
    rng = float(b)
    post = m.geom(DEST_POST)
    edge = float(post.pos[1] + post.size[1])
    d0 = mj.MjData(m)
    roll, pitch = imu_roll_pitch(q)
    d0.qpos[0:3] = [0., 0., PLACE_BASE_Z]
    d0.qpos[3:7] = dest_fit_attitude(np.asarray(q, float), roll, pitch, imu_yaw=True)
    d0.qpos[7:] = np.asarray(joints, float)
    dp = np.ascontiguousarray(np.asarray(depth)[::2, ::2]).astype(np.float32)
    K_dec = intrinsics((2 * dp.shape[0], 2 * dp.shape[1])).astype(float)
    K_dec[:2, :] *= 0.5
    hit = rack_front_gap_k(m, d0, dp, rng, 0.0, noise_spec=noise_spec, K=K_dec, edge_base_z=PLACE_BASE_Z if RP.EDGE_WINDOW == 'pelvis' else 0.)
    if hit is None:
        return None
    return (float(hit[0]), float(hit[1]), float(edge - hit[2]))


# Error bounds. ERR_BOUND: offline error study (10 constant draws; study script and json not in this repository). Largest absolute error over the
# 10 draws, all error sources combined (mount 0.5 deg / 2 mm assumed, encoder 0.002 rad, gyro bias 0.1 deg/s with standstill
# correction, depth model), plus the largest single-source gyro term without correction (linear sum, conservative).
# Not included: per-pixel depth noise (the study used one scalar per frame), more than one run, and other posture or stance cases.
ERR_BOUND = dict(x=0.0103, y=0.0108, yaw_deg=0.51, front=0.0135,
                 basis=('uncalibrated head mount 0.5 deg / 2 mm assumed; largest of 10 draws, all error sources, plus the gyro '
                        'term without correction (linear sum: x, y, front and yaw 0.463 mount-only plus 0.045 gyro = 0.51); '
                        'single recorded run, per-frame (not per-pixel) depth noise'))
# The same with TRIM_REST_EDGE_WINDOW=pelvis, from a study of its own (440 combined draws on 22 pictures of 11 stands; not in this repository): x, y and yaw are its largest values plus the gyro term.
# front could NOT be formed as above: there it was the largest error of the point 0.45 m ahead over the draws themselves, and no rule gives 0.0135 back from the other three. Here it is the worst case
# from the other three together, the whole distance in the plane: sideways 0.0124 + 0.45 sin(0.69 deg) = 0.01782, forward 0.0139 + 0.45 (1 - cos(0.69 deg)) = 0.01393, together 0.02262, rounded up 0.0227
# (without the small second term forward it would be 0.02260, rounded up 0.0226; the same rule on the old numbers gives 0.0181). It is a limit from above until the study gives the point itself. No program reads front.
# Depth noise per POINT: the study has it (from its program, read by the lead): each of the 440 draws has fresh Gaussian noise of 0.6 mm, the declared value, at every picture point with depth. So the bound covers 0.6 mm;
# alone it moved y there by 1.02 mm at most. The bound does NOT cover 3 mm per point. The edge is the largest value of its points and the new window takes more of them, so noise per point moves y to one side (smaller).
# Calculated on made-up pictures at known places (noise alone, 27 places, 10 draws each): y by -0.5 mm on average and -0.9 mm at the worst place for 0.6 mm; by -2.5 and -4.5 mm for 3 mm, 5.8 mm in a single picture; range by
# 0.2 mm and heading by 0.06 deg at most (means of a place). For 3 mm, added to 0.0124 in full, y would be 16.9 mm (mean of the worst place) or 18.2 mm (single picture); 440 made-up draws with mount and encoder errors
# stayed at 11.0 mm, but they do not contain the study's worst draw. The bound is not changed by this.
ERR_BOUND_PELVIS = dict(x=0.0139, y=0.0124, yaw_deg=0.69, front=0.0227,
                        basis=('variant with the gap edge relative to the pelvis; uncalibrated head mount 0.5 deg / 2 mm assumed; largest of 440 combined '
                               'draws on 22 pictures of 11 stands, plus the gyro term without correction'))
# Odometry at the walk end (seven named walks; study output not in this repository). Lateral error odo - truth: 11.4, 13.8, 38.6, 27.8,
# 21.9, 19.5, 27.3 mm: mean 22.9, sample sd 9.3, n = 7; no walk negative. Upper prediction bound (t 0.975, 6 df, times
# sqrt(1 + 1/n)) = 47.2 mm. Range error odo - truth: 6.0, 2.0, -14.5, -6.0, 1.5, 1.0, -6.6 mm: mean -2.4, sd 7.0; bound 20.6 mm.
# The guard uses fit minus odometry: lateral within +-(ODO_LAT_UP + ERR_Y) (symmetric; the sign of the seven errors is not proof),
# range within +-(ODO_RANGE_BAND + ERR_X). Seven walks cannot prove these bounds; a walk outside them is refused, not accepted.
# They stay at 0.0309 and 0.058 m with TRIM_REST_EDGE_WINDOW=pelvis, too: the larger bound of the record (ERR_BOUND_PELVIS) does not widen the guard.
ODO_LAT_UP_M = 0.0472
ODO_RANGE_BAND_M = 0.0206
ODO_LAT_WINDOW = (-(ODO_LAT_UP_M + ERR_BOUND['y']), ODO_LAT_UP_M + ERR_BOUND['y'])   # symmetric: the sign of the seven walks is not proof
ODO_RANGE_WINDOW_M = ODO_RANGE_BAND_M + ERR_BOUND['x']


def declared_bound():
    """The error bound that the record of the rest pose carries, by the window of the edge points."""
    return dict(ERR_BOUND_PELVIS if RP.EDGE_WINDOW == 'pelvis' else ERR_BOUND)


def pelvis_in_rack(rec):
    """Pelvis pose in the rack-post frame from a record: (position (x, y, z) m, yaw deg). Front planes at x = 0."""
    return np.array([rec['x'], rec['y'], rec['z']], float), float(rec['yaw'])


def rack_in_base(rec):
    """Rack-post frame origin and yaw seen from the base (pelvis) frame: position (m), yaw (deg). A LEVEL frame (yaw only):
    roll and pitch of the pelvis are not applied (the record's attitude carries them; a caller that needs them must add them).
    Inverse of the pelvis pose: p_rack_in_base = -Rz(-yaw) p, yaw_rack_in_base = -yaw. Free joint: x forward, y left, z up."""
    p, yaw = pelvis_in_rack(rec)
    a = -math.radians(yaw)
    R = np.array([[math.cos(a), -math.sin(a), 0.], [math.sin(a), math.cos(a), 0.], [0., 0., 1.]])
    return -R @ p, -yaw


def odometry_guard(fit_range, fit_lat, odo_xy):
    """Refusal reason or None. odo_xy = (pelvis x, pelvis y) from the policy odometry at the take-over, in the rack-post frame.
    Refuses when odometry is missing or not finite. Non-finite values refuse (comparisons written so that NaN refuses)."""
    if odo_xy is None:
        return 'no odometry'
    try:
        ox, oy = float(odo_xy[0]), float(odo_xy[1])
    except (KeyError, TypeError, ValueError, IndexError, AttributeError):
        return 'no odometry'
    if not (math.isfinite(ox) and math.isfinite(oy)):
        return 'no odometry'
    if not (math.isfinite(fit_range) and math.isfinite(fit_lat)):
        return 'fit_not_finite'
    if not (abs((fit_range) - (-ox)) <= ODO_RANGE_WINDOW_M):
        return 'odometry_range'
    dlat = fit_lat - oy
    if not (ODO_LAT_WINDOW[0] <= dlat <= ODO_LAT_WINDOW[1]):
        return 'odometry_lateral'
    return None


class RestFromFeetGate:
    """RestPose started at the feet gate. Tick based: call step() every control tick with gyro and accelerometer, and with the
    head depth frame at the carry rate. Returns None while pending; the accepted record once accepted; or 'not measured' when no
    fit is accepted within REFUSE_S seconds of the gate.

    Accepted record: {x, y, z, yaw, attitude, sigma, t, err_bound}; err_bound: ERR_BOUND (largest of 10 draws, see its basis),
    with TRIM_REST_EDGE_WINDOW=pelvis ERR_BOUND_PELVIS
    odo_xy: policy odometry (pelvis x, y in the rack-post frame) at the walk end; required, without it every fit is refused.
    The 'front' bound is for a point 0.45 m ahead of the pelvis.
    Known limit: the lateral guard catches the +-141 mm slot-pitch errors on all seven walks. For a 24 mm post-width error the
    seven matched pairs give 1 refusal in 14 cases (-24 mm on s22 only; +24 mm is accepted on all seven): not separated.
    The window is symmetric (+-58 mm) although the odometry error has one sign on the seven walks, so positive fit errors up to
    about 70 to 97 mm pass on those walks (negative ones up to 19 to 47 mm).
      x, y   pelvis x (= -range) and pelvis y (= lateral), metres
      z      the pelvis height passed by the caller (PLACE_BASE_Z by default); NOT estimated by the rest fit
      yaw    degrees, from the fused attitude's yaw plus the depth fit heading
      attitude  wxyz: the fused attitude turned about world z by the heading correction (its yaw equals yaw)
      sigma  {x, y} sample sd of the REST_CONS_N accepted fits (metres); yaw_deg: sd of the depth heading correction (degrees)
      t      time of acceptance (s)
    """

    def __init__(self, q_gate, t_gate, fit, b_range, pelvis_z=PLACE_BASE_Z, tau=None, odo_xy=None, refuse_s=None):
        # noise_spec is a fit argument: pass NOMINAL_NOISE (as Carry._fit_q passes nav.noise_spec) for a noise-aware run
        require_yaw_flag(DEST_FIT_IMU_YAW)
        if b_range is None or not math.isfinite(float(b_range)):
            raise ValueError('rest pose from the feet gate needs a finite odometry range seed (b_range)')
        if t_gate is None or not math.isfinite(float(t_gate)):
            raise ValueError('rest pose from the feet gate needs the gate time t_gate')
        kw = {} if tau is None else {'tau': tau}
        if refuse_s is not None:
            kw['refuse_s'] = refuse_s
        self._result = None
        self.reason = None
        self.last_refusal = None
        self.odo_xy = odo_xy          # validated by odometry_guard (malformed or non-finite values refuse, they do not raise)
        self.refusals = {}
        def guarded(depth, joints, q, b):
            f = fit(depth, joints, q, b)
            if f is None:
                self.last_refusal = 'no_fit'
                self.refusals['no_fit'] = self.refusals.get('no_fit', 0) + 1
                return None
            why = odometry_guard(float(f[0]), float(f[2]), self.odo_xy)
            if why is not None:
                self.last_refusal = why    # this fit is refused; the consistency set is reset by RestPose (no_fit)
                self.refusals[why] = self.refusals.get(why, 0) + 1
                return None
            self.last_refusal = None
            return f
        self.rp = RestPose(np.asarray(q_gate, float), t_gate, guarded, b_range,
                           attitude_label='fused (gyro integration from the feet gate, accelerometer roll and pitch)', **kw)
        self.pelvis_z = float(pelvis_z)

    def again(self, end=''):
        """The robot's own stand refuses the record that was just accepted: all pictures anew within the same time limit (the fits before it are dropped at the next tick, with the robot not standing yet); with a text in end the measurement is over."""
        self._result = self.reason = None
        self.rp.done = False
        self.rp.record.update(status=None, accepted=False, first_accept_t=None, gate_reason=None, range=None, lateral=None, yaw=None, t=None)
        if not end:
            return None
        self.rp._finish(STATUS_NOT_MEASURED, reason=end)
        self.reason = end
        return 'not measured'

    def step(self, t, gyro, accel, joints, depth=None):
        if self._result is not None:
            return self._result
        out = self.rp.step(t, gyro, accel, joints, depth=depth)
        if out is not None:
            buf = self.rp.cons.buf
            rs = np.array([b[0] for b in buf]); es = np.array([b[1] for b in buf]); hs = np.array([b[2] for b in buf])
            sd = lambda x: float(np.std(x, ddof=1)) if len(x) > 1 else 0.0
            # attitude: the fused quaternion turned about world z by the accepted heading correction (its yaw equals yaw)
            h = float(hs[-1])
            qz = np.array([math.cos(h / 2), 0., 0., math.sin(h / 2)])
            q = np.zeros(4); mj.mju_mulQuat(q, qz, np.asarray(self.rp.fusion.q, float))
            self.reason = 'accepted'
            self._result = dict(err_bound=declared_bound(), x=-float(out['range']), y=float(out['lateral']), z=self.pelvis_z,
                                yaw=RP.quat_yaw_deg(q), attitude=[float(v) for v in q], sigma=dict(x=sd(rs), y=sd(POST_EDGE_Y - es),
                                                                          yaw_deg=math.degrees(sd(hs))),
                                t=float(out['t']))
            return self._result
        if self.rp.done and self.rp.record.get('status') == STATUS_NOT_MEASURED:
            counts = dict(self.refusals)
            for row in (self.rp.record.get('rows') or []):
                g = row.get('gate_reason')
                if g in ('heading_limit', 'gyro_disagree'):          # RestPose refusals on the heading
                    counts[g] = counts.get(g, 0) + 1
            counts = ', '.join('%s x%d' % (k, v) for k, v in sorted(counts.items())) or 'no refused fits'
            self.reason = '%s; fit refusals: %s; last fit: %s' % (self.rp.record.get('gate_reason'), counts, self.last_refusal)
            return 'not measured'
        return None


DEPTH_MAX_AGE_S = 0.15     # a carry frame older than this at its tick is not passed to the gate (carry frames are 100 ms)


def carry_to_full(depth):
    """Carry frames are 270 x 480: repeat each pixel 2 x 2 to the 540 x 960 convention of transit_rest_fit (as the recorded tests do)."""
    return np.repeat(np.repeat(np.asarray(depth), 2, 0), 2, 1)


class GateFeeder:
    """Per-tick adapter for the live policy around RestFromFeetGate.

    tick(t, row, depth=None, t_depth=None): call every 1 ms from the feet gate on.
      t        time in s (the sample clock, 1 ms steps)
      row      the joint/IMU bus row, shape (94,): joints row[0:43], joint rates row[43:86], gyro row[86:89] (rad/s),
               accelerometer row[89:92] (m/s2), tactile row[92:94] (layout: trimstack/sensor_replay.py sample())
      depth    the carry depth frame, shape (270, 480), when a new frame arrives, else None
      t_depth  its capture time (s). A frame is passed on only if 0 <= t - t_depth <= DEPTH_MAX_AGE_S (+1e-9) and
               t_depth is later than the last frame passed (a held frame is not fitted twice).
    Returns None while pending; the accepted record (a dict), at every tick from acceptance on; or 'not measured'.
    self.reason gives the text, including the count of dropped frames by cause.
    Construction raises when TRIM_DEST_FIT_IMU_YAW is not 1 or b_range is not finite: the caller checks at start-up.
    stand (run_b_parts.RestStand) or None (default: everything as without it). With it a picture counts only when it was taken while the robot stood (stand.step),
    fits from before a movement are dropped, the time limit is stand.refuse_s, and stand.accept has the last word on the record: refused once, everything is measured again; refused twice, the rest pose is not measured.
    """

    def __init__(self, q_gate, t_gate, b_range, odo_xy, root, pelvis_z=PLACE_BASE_Z, full_res=False, stand=None):
        def fit(depth, joints, q, b):
            return transit_rest_fit(depth if full_res else carry_to_full(depth), joints, q, b, root, flag_yaw=True)
        self.stand = stand
        self.gate = RestFromFeetGate(q_gate, t_gate, fit, b_range, pelvis_z=pelvis_z, odo_xy=odo_xy, refuse_s=None if stand is None else stand.refuse_s)
        self.t_gate = float(t_gate)
        self.last_t_depth = None
        self.dropped = {'stale': 0, 'repeat': 0, 'no_time': 0, 'shape': 0}
        self.full_res = bool(full_res)     # True: the head camera frame 540 x 960 as delivered (no 2 x 2 repeat)

    @property
    def reason(self):
        r = self.gate.reason
        drops = ', '.join('%s x%d' % (k, v) for k, v in self.dropped.items() if v)
        return (r or '') + ('; dropped frames: ' + drops if drops else '') or None

    def tick(self, t, row, depth=None, t_depth=None):
        row = np.asarray(row, float)
        if row.shape != (94,):
            raise ValueError('GateFeeder.tick needs the 94-value bus row, got shape %s' % (row.shape,))
        if depth is not None:
            if t_depth is None:
                self.dropped['no_time'] += 1
                depth = None
            elif not (0.0 - 1e-9 <= float(t) - float(t_depth) <= DEPTH_MAX_AGE_S + 1e-9):
                self.dropped['stale'] += 1
                depth = None
            elif self.last_t_depth is not None and float(t_depth) <= self.last_t_depth:
                self.dropped['repeat'] += 1
                depth = None
            elif np.shape(depth) != ((540, 960) if self.full_res else (270, 480)):
                self.dropped['shape'] += 1
                depth = None
            else:
                self.last_t_depth = float(t_depth)
        if self.stand is None or self.gate._result is not None:
            return self.gate.step(float(t), row[86:89], row[89:92], row[0:43], depth=depth)
        since = self.stand.step(float(t), row[0:43], row[86:89])
        if since is None:
            self.gate.rp.cons.buf = []             # what was fitted before a movement does not count any more
        if depth is not None and (since is None or float(t_depth) < since - 1e-9):
            self.dropped['moving'] = self.dropped.get('moving', 0) + 1
            depth = None
        out = self.gate.step(float(t), row[86:89], row[89:92], row[0:43], depth=depth)
        if self.gate._result is None or self.stand.accept(self.gate._result):      # the record of this very tick
            return out
        return self.gate.again('' if self.stand.refused < 2 else self.stand.why)
