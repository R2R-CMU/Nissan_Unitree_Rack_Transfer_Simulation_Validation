"""ArmInsertion: tick-rate controller for inserting the part into the rack along a stored path.

States: 'lead' (piece 1: pelvis move and lead-in, ends at the stop), 'stop' (hold at the stop, retarget in the background),
'enter' (piece 2: stop to the lowering start), 'lower' (piece 3: lowering), 'seated' (path finished, hold).
Internal state 'retreat' runs piece 1 backwards when the hold at the stop is refused or times out.

Pelvis pose convention: position + quaternion (w, x, y, z) of the physical free joint (Rz Ry Rx).
The MuJoCo model is used for forward kinematics, the gravity bias and the part-COM Jacobian. The path file is read
once in __init__ (np.load with allow_pickle=False) and validated. No file access and no simulator truth in step().

Interface:
    arm = ArmInsertion(path_file, model, part_mass, part_com, retarget_fn=None, allow_entry=None)
    arm.start(t0)
    arm.at_stop(W_measured, (pelvis_pos, pelvis_quat))      # background retarget(); returns 'pending' or a refusal
    out = arm.step(t, joints8, rates8, imu_quat, (pelvis_pos, pelvis_quat))
    out keys: state, status ('ok' | 'refused'), reason, q_ref, qd_ref, tau_ff, q_cmd, q_meas, comp, integral,
              leading_err_mm
"""
import threading
import os
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation as Rot

JOINTS = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
          'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint']
WRIST_BODY = 'right_wrist_yaw_link'
PART_BODY = 'part_S15'
G = 9.81
HOLD_MAX_S = 6.0      # hold at the stop at most this long, then retreat
SETTLE_MM = 2.0       # leading end within this of its reference ...
SETTLE_S = 0.3        # ... for this long before 'enter'
I_LIM = 0.010         # integral limit per joint (rad)
V_LIM = 0.02          # per-tick command step limit (rad)
LAM = 0.05            # DLS damping
KN = 0.2              # null-space pull towards the reference
KI = 0.05             # leaky integral gain
DT = 0.01
STEP_MAX = 0.02       # path step limit per row (rad)
SPEED_MAX = {'lead': 0.5, 'enter': 1.0, 'lower': 1.2}
ACC_MAX = {'lead': 2.0, 'enter': 4.0, 'lower': 8.0}


def _finite(*arrays):
    return all(np.all(np.isfinite(np.asarray(a, float))) for a in arrays)


def _quat_ok(quat):
    q = np.asarray(quat, float)
    return q.shape == (4,) and _finite(q) and np.linalg.norm(q) > 1e-6


class ArmPathRefused(Exception):
    """A path provider refused: the run ends FAILED before the arm moves, with this reason."""


def no_template_rule(env):
    """Run B (TRIM_RUN_B=1) takes no insert template: the arm moves only by the plan of the run. A set variable, also an empty one, is refused by name, so no path file can reach such a run."""
    if env.get('TRIM_INSERT_CONSTANT_TEMPLATE') is not None:
        raise ValueError('TRIM_RUN_B=1 takes no insert template: TRIM_INSERT_CONSTANT_TEMPLATE must be unset (got %r)' % env.get('TRIM_INSERT_CONSTANT_TEMPLATE'))


NO_TEMPLATE = 'no template (run B)'       # in place of the hash of the path file in the log


def no_path(*_, **__):
    """In place of a path provider in run B, where nobody calls it. If a later change does: at the call in insert_cont.py the run ends refused and gets no arm command from here; inside the driver of run B its
    own rule for errors applies (refused, hold, end)."""
    raise ArmPathRefused('run B has no insert path: the arm module must not ask for one')


no_path.name = 'none (run B)'


def constant_provider(template_file, duration_s=20.0):
    """Provider 'constant' (S0-16a): row 0 = present pelvis pose and joints, every row the same, in-hand W as given, duration_s.
    Posture is taken from the template path file (the S0-16 path). The rest and joint checks then pass by construction."""
    tz = np.load(template_file, allow_pickle=False)
    p_names = np.asarray(tz['posture_names']); p_values = np.asarray(tz['posture_values'])
    n = int(round(float(duration_s) * 100)) + 1

    def provider(pose, joints, W):
        pos, quat = pose
        joints = np.asarray(joints, float); W = np.asarray(W, float)
        if not (_finite(pos, quat, joints, W) and _quat_ok(quat)):
            raise ArmPathRefused('present pelvis pose, joints or in-hand W not finite')
        if joints.shape != (8,) or W.shape != (4, 4):
            raise ArmPathRefused('joints must have 8 values and W 4x4')
        return dict(joint_names=np.array(JOINTS), t=np.arange(n) * DT, q=np.tile(joints, (n, 1)),
                    base_ref_pos=np.tile(np.asarray(pos, float), (n, 1)), base_ref_quat=np.tile(np.asarray(quat, float), (n, 1)),
                    W=W, piece1_duration_s=duration_s / 2.0, piece2_duration_s=duration_s / 2.0,
                    posture_names=p_names, posture_values=p_values)
    provider.name = 'constant (row 0 = present pose, %.1f s)' % duration_s
    return provider


class ArmInsertion:
    def __init__(self, path_file, model, part_mass, part_com, retarget_fn=None, allow_entry=None, part_geom_model=None, planned=False):
        self.m = model
        # the part mesh (for the leading end) comes from part_geom_model when the control model has no part body
        self.gm = part_geom_model if part_geom_model is not None else model
        self.d = mujoco.MjData(model)
        self.part_mass = float(part_mass)
        self.part_com = np.asarray(part_com, float)
        self.retarget_fn = retarget_fn
        self.allow_entry = allow_entry
        # planned: the path is played as planned, no correction (S0-16, TRIM_INSERT_NO_RETARGET=1): stop -> entry at once
        self.planned = bool(planned)
        self.jadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in JOINTS])
        self.jdof = np.array([model.jnt_dofadr[model.joint(n).id] for n in JOINTS])
        self.jlo = np.array([model.jnt_range[model.joint(n).id, 0] for n in JOINTS])
        self.jhi = np.array([model.jnt_range[model.joint(n).id, 1] for n in JOINTS])
        # S0-16 path sources: a file (path_file), or a provider called at the arm start with the present pose (prepare()).
        # The provider interface: provider(pose=(pelvis_pos, pelvis_quat), joints=joints8, W=4x4) -> path dict, or raises ArmPathRefused.
        self.path_ready = False
        self.path_source = 'none'
        self.t = self.q = self.base_pos = self.base_quat = self.W_plan = None
        self.posture = {}; self.posture_adr = {}; self.shift_m = np.zeros(3)
        self.d1 = self.d2 = None; self.i1 = self.i2 = None
        if path_file is not None:
            z = np.load(path_file, allow_pickle=False)
            self.adopt({k: z[k] for k in z.files})
            self.path_source = 'file: %s' % os.path.basename(str(path_file))
        self.body_wrist = model.body(WRIST_BODY).id
        self.body_part = self.gm.body(PART_BODY).id
        self.geoms = [g for g in range(self.gm.ngeom) if self.gm.geom_bodyid[g] == self.body_part and self.gm.geom_contype[g]]
        self.integral = np.zeros(8)
        self.q_prev = None
        self.state = 'lead'
        self.t0 = None; self.t_state0 = None; self.hold_t0 = None; self.settle_t0 = None; self.retreat_t0 = None
        self._lock = threading.Lock()
        self._thread = None
        self.stop_status = 'none'; self.stop_reason = ''
        self._W_meas = None
        self.log = []
        self.last_good = None

    # ------------------------------------------------------------------ path sources
    def adopt(self, d):
        """Set the path from a dict with the file keys. On a ValueError the fields may be partly set; path_ready stays False and the run ends FAILED. (joint_names, t, q, base_ref_pos, base_ref_quat, W, piece1/2_duration_s,
        posture_names, posture_values, optional shift_m). Same checks for a file and for a provider."""
        names = [str(n) for n in d['joint_names']]
        if names != JOINTS:
            raise ValueError('joint_names do not match the module order')
        self.t = np.asarray(d['t'], float); self.q = np.asarray(d['q'], float)
        self.base_pos = np.asarray(d['base_ref_pos'], float); self.base_quat = np.asarray(d['base_ref_quat'], float)
        # body shift of the planned path (m): optional in the file; a missing shift is zero (the reference is base_ref_pos per row anyway)
        if 'shift_m' in d:
            sh = np.asarray(d['shift_m'], float).ravel()
            if sh.size not in (2, 3):
                raise ValueError('shift_m must have 2 or 3 entries')
            self.shift_m = np.concatenate([sh, np.zeros(3 - sh.size)])
        else:
            self.shift_m = np.zeros(3)
        if np.any(np.abs(self.shift_m) > 0.0) and os.environ.get('TRIM_TEST_PEL_SHIFT') != '1':
            raise ValueError('path has a nonzero body shift (%s m): refused; a shifted case must pass on the bench first (TRIM_TEST_PEL_SHIFT=1 for tests only)' % self.shift_m.tolist())
        self.W_plan = np.asarray(d['W'], float)
        self.d1 = float(d['piece1_duration_s']); self.d2 = float(d['piece2_duration_s'])
        self.posture = {str(k): float(v) for k, v in zip(d['posture_names'], d['posture_values'])}
        if not _finite(self.t, self.q, self.base_pos, self.base_quat, self.W_plan):
            raise ValueError('path holds non-finite values')
        self.i1 = int(round(self.d1 * 100)); self.i2 = self.i1 + int(round(self.d2 * 100))
        self._check_path()
        self.posture_adr = {}
        for n, v in self.posture.items():
            try:
                self.posture_adr[self.m.joint(n).id] = (self.m.jnt_qposadr[self.m.joint(n).id], v)
            except KeyError:
                pass
        self.path_ready = True

    def prepare(self, provider, pelvis_pos, pelvis_quat, joints8, W):
        """Build the path for the present pose through the provider. A refusal (ArmPathRefused) propagates; nothing is set then."""
        if self.path_ready:
            raise RuntimeError('the path is already set')
        d = provider(pose=(np.asarray(pelvis_pos, float), np.asarray(pelvis_quat, float)),
                     joints=np.asarray(joints8, float), W=np.asarray(W, float))
        if not isinstance(d, dict):
            raise ArmPathRefused('provider returned no path')
        try:
            self.adopt(d)
        except (ValueError, KeyError, TypeError, IndexError) as exc:
            raise ArmPathRefused('provider path rejected: %s' % exc)
        self.path_source = 'provider: %s' % getattr(provider, 'name', 'provider')

    # ------------------------------------------------------------------ path checks
    def _check_path(self):
        dq = np.abs(np.diff(self.q, axis=0)).max(axis=1)
        if dq.max() > STEP_MAX:
            raise ValueError('path step %.4f rad exceeds %.3f at row %d' % (dq.max(), STEP_MAX, int(dq.argmax())))
        if not np.allclose(np.diff(self.t), DT, atol=1e-9):
            raise ValueError('path time grid is not 100 Hz')

    # ------------------------------------------------------------------ MuJoCo kinematics
    def _set(self, pos, quat, q8):
        d = self.d
        d.qpos[0:3] = pos
        d.qpos[3:7] = quat
        for adr, v in self.posture_adr.values():
            d.qpos[adr] = v
        d.qpos[self.jadr] = q8
        mujoco.mj_kinematics(self.m, d)

    def wrist_T(self, pos, quat, q8):
        self._set(pos, quat, q8)
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[self.body_wrist].reshape(3, 3)
        T[:3, 3] = self.d.xpos[self.body_wrist]
        return T

    def part_verts(self, T_part):
        # part mesh vertices in the part body frame, cached once (the geoms are fixed)
        if getattr(self, '_pv_local', None) is None:
            out = []
            gm = self.gm
            for g in self.geoms:
                if gm.geom_type[g] != 7:
                    continue
                mid = gm.geom_dataid[g]; a = gm.mesh_vertadr[mid]; n = gm.mesh_vertnum[mid]
                V = gm.mesh_vert[a:a + n]
                Rl = np.empty((3, 3)); mujoco.mju_quat2Mat(Rl.reshape(-1), gm.geom_quat[g])
                out.append(V @ Rl.T + gm.geom_pos[g])
            self._pv_local = np.vstack(out)
        return self._pv_local @ T_part[:3, :3].T + T_part[:3, 3]

    def leading_end_x(self, pos, quat, q8, W):
        Tp = self.wrist_T(pos, quat, q8) @ W
        return float(self.part_verts(Tp)[:, 0].max())

    # ------------------------------------------------------------------ feedforward
    def feedforward(self, joints, pos, quat, W):
        d = self.d
        self._set(pos, quat, joints)
        d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, d)
        tau = d.qfrc_bias[self.jdof].copy()
        Tp = self.wrist_T(pos, quat, joints) @ W           # part pose in the world, in-hand W on the wrist chain
        com = Tp[:3, 3] + Tp[:3, :3] @ self.part_com
        jacp = np.zeros((3, self.m.nv))
        mujoco.mj_jac(self.m, d, jacp, None, com, self.body_wrist)   # chain of the wrist (part is a free body in the model)
        tau += jacp[:, self.jdof].T @ np.array([0.0, 0.0, self.part_mass * G])   # bias sign: +m g through the chain
        return tau

    # ------------------------------------------------------------------ path reference
    def _ref(self, idx):
        x = float(np.clip(idx, 0, len(self.t) - 1))
        i = int(np.floor(x)); f = x - i; j = min(i + 1, len(self.t) - 1)
        q = (1 - f) * self.q[i] + f * self.q[j]
        qd = (self.q[j] - self.q[i]) / DT if j > i else np.zeros(8)
        bp = (1 - f) * self.base_pos[i] + f * self.base_pos[j]
        bq = (1 - f) * self.base_quat[i] + f * self.base_quat[j]
        return q, qd, bp, bq / np.linalg.norm(bq)

    # ------------------------------------------------------------------ compensation
    def compensate(self, q_ref, base_ref_pos, base_ref_quat, base_now_pos, base_now_quat, q_meas):
        """Damped least squares on the wrist pose: planned (q_ref, base_ref) against estimated (base_now, measured joints).
        Two steps, per-step limit, null-space pull to q_ref, leaky integral (limit 10 mrad), joint limits."""
        T_plan = self.wrist_T(base_ref_pos, base_ref_quat, q_ref)
        q = np.asarray(q_meas, float).copy(); total = np.zeros(8)
        # one damped least-squares step per tick, Jacobian analytic (mj_jac) at the last configuration
        Te = self.wrist_T(base_now_pos, base_now_quat, q)
        mujoco.mj_comPos(self.m, self.d)
        jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
        mujoco.mj_jac(self.m, self.d, jp, jr, Te[:3, 3], self.body_wrist)
        J = np.vstack([jp[:, self.jdof], jr[:, self.jdof]])
        f = np.r_[T_plan[:3, 3] - Te[:3, 3], Rot.from_matrix(T_plan[:3, :3] @ Te[:3, :3].T).as_rotvec()]
        dq = J.T @ np.linalg.solve(J @ J.T + LAM ** 2 * np.eye(6), f)     # J = d(wrist pose)/dq, f = target - current
        dq += (np.eye(8) - np.linalg.pinv(J) @ J) @ (KN * (q_ref - q))
        dq = np.clip(dq, -V_LIM, V_LIM)
        q = q + dq; total += dq
        self.integral = np.clip(0.99 * self.integral + KI * total, -I_LIM, I_LIM)   # leak 1% per tick
        cmd = np.clip(q + self.integral, np.r_[self.jlo[:7], self.jlo[7]], np.r_[self.jhi[:7], self.jhi[7]])
        return cmd, self.integral.copy()

    # ------------------------------------------------------------------ retarget in the background
    def at_stop(self, W_measured, pelvis_pose_estimate):
        if self.retarget_fn is None:
            self.stop_status, self.stop_reason = 'refused', 'no retarget function'
            return self.stop_status
        p, qu = pelvis_pose_estimate
        if self.state != 'stop':
            self.stop_status, self.stop_reason = 'refused', 'at_stop outside the stop state (state %s)' % self.state
            return self.stop_status
        if not (_finite(W_measured, p) and _quat_ok(qu)):
            self.stop_status, self.stop_reason = 'refused', 'non-finite or zero input'
            return self.stop_status
        self._token = getattr(self, '_token', 0) + 1
        token = self._token
        W = np.asarray(W_measured, float).copy()
        args = dict(route=self.q[self.i1:self.i2 + 1].copy(), base_now=(np.asarray(p, float), np.asarray(qu, float)),
                    W_now=W, q_stop=self.q[self.i1].copy())
        with self._lock:
            self._W_meas = W
            self.stop_status, self.stop_reason = 'pending', ''

        def job():
            try:
                res = self.retarget_fn(args)
                ok = bool(res.get('ok'))
                with self._lock:
                    if token != self._token:
                        return                      # a newer call owns the status
                    self.stop_status = 'ok' if ok else 'refused'
                    self.stop_reason = '' if ok else str(res.get('reason', 'retarget refused'))
                    if ok and res.get('q') is not None:
                        self._enter_rows = np.asarray(res['q'], float)
            except Exception as exc:
                with self._lock:
                    if token == self._token:
                        self.stop_status, self.stop_reason = 'refused', 'retarget error: %s' % exc
        self._thread = threading.Thread(target=job, daemon=True)
        self._thread.start()
        return 'pending'

    # ------------------------------------------------------------------ tick
    def start(self, t0):
        self.t0 = float(t0); self.t_state0 = float(t0); self.state = 'lead'; self.path_idx = 0.0
        self.integral = np.zeros(8); self.q_prev = None; self.settle_t0 = None; self.hold_t0 = None
        self.stop_status, self.stop_reason = 'none', ''; self._W_meas = None; self._enter_rows = None; self._token = getattr(self, '_token', 0) + 1

    def _set_state(self, new, t, why=''):
        self.state = new; self.t_state0 = t
        self.log.append({'t': t, 'event': 'state', 'to': new, 'reason': why})

    def step(self, t, joints, rates, imu_quat, pelvis_pose_estimate):
        if self.t0 is None:
            raise RuntimeError('call start(t0) first')
        p_est, quat_est = pelvis_pose_estimate
        if not (_finite(t, joints, rates, imu_quat, p_est, quat_est) and _quat_ok(quat_est) and _quat_ok(imu_quat)):
            out = dict(self.last_good) if self.last_good else {}
            out.update(t=t, state=self.state, status='refused', reason='non-finite input')
            self.log.append({'t': t, 'event': 'refused', 'reason': 'non-finite input'})
            return out
        joints = np.asarray(joints, float)
        p_est = np.asarray(p_est, float)
        quat_est = np.asarray(quat_est, float) / np.linalg.norm(quat_est)
        W = self._W_meas if self._W_meas is not None else self.W_plan
        # --- state machine
        if self.state == 'lead' and (t - self.t0) * 100.0 >= self.i1:
            self._set_state('stop', t, 'piece 1 done'); self.hold_t0 = t
        if self.state == 'stop' and self.planned:
            self._set_state('enter', t, 'path as planned, no correction')
        if self.state == 'stop':
            if self.stop_status == 'refused':
                self._set_state('retreat', t, 'retarget refused: ' + self.stop_reason); self.retreat_t0 = t
            elif self.stop_status == 'ok' and self._settled(t, joints, p_est, quat_est, W) and (self.allow_entry is None or self.allow_entry()):
                self._set_state('enter', t, 'retarget ok, settled, entry allowed')
            elif t - self.hold_t0 > HOLD_MAX_S:
                why = self.stop_reason or ('not settled' if self.stop_status == 'ok' else 'retarget pending')
                if self.allow_entry is not None and not self.allow_entry() and self.stop_status == 'ok':
                    why = 'entry not allowed by the standing controller'
                self._set_state('retreat', t, 'hold timeout: ' + why); self.retreat_t0 = t
        if self.state == 'enter' and (t - self.t_state0) * 100.0 + self.i1 >= self.i2:
            self._set_state('lower', t, 'piece 2 done')
        if self.state == 'lower' and (t - self.t_state0) * 100.0 + self.i2 >= len(self.t) - 1:
            self._set_state('seated', t, 'path done')
        # --- reference index on the stored rows
        if self.state == 'lead':
            idx = (t - self.t0) * 100.0
        elif self.state == 'stop':
            idx = float(self.i1)
        elif self.state == 'enter':
            idx = self.i1 + (t - self.t_state0) * 100.0
            if self._enter_rows is not None:
                rows = self._enter_rows; n = len(rows) - 1
                x = float(np.clip(idx - self.i1, 0, self.i2 - self.i1)) / max(self.i2 - self.i1, 1) * n
                i = int(np.floor(x)); f = x - i; j = min(i + 1, n)
                q_ret = (1 - f) * rows[i] + f * rows[j]
                self._override_q = q_ret
        elif self.state == 'lower':
            idx = self.i2 + (t - self.t_state0) * 100.0
        elif self.state == 'retreat':
            idx = self.i1 - (t - self.retreat_t0) * 100.0
            if idx <= 0:
                self._set_state('retreated', t, 'retreat finished at the path start')
                idx = 0.0
        elif self.state == 'retreated':
            idx = 0.0
        else:
            idx = float(len(self.t) - 1)
        q_ref, qd_ref, bp, bq = self._ref(idx)
        self.path_idx = float(idx)            # time on the arm path = path_idx / 100 (read by the continuation's table law, S0-16)
        if self.state == 'enter' and getattr(self, '_override_q', None) is not None:
            q_ref = self._override_q                 # retargeted rows (when retarget_fn returns 'q')
        self._override_q = None
        if self.state == 'retreat':
            qd_ref = -qd_ref
        tau_ff = self.feedforward(joints, p_est, quat_est, W)
        cmd, integ = self.compensate(q_ref, bp, bq, p_est, quat_est, joints)
        if self.q_prev is not None:
            cmd = np.clip(cmd, self.q_prev - V_LIM, self.q_prev + V_LIM)
        self.q_prev = cmd.copy()
        lead_err = 1e3 * abs(self.leading_end_x(p_est, quat_est, joints, W) - self.leading_end_x(bp, bq, q_ref, self.W_plan))
        out = dict(t=t, state=self.state, status='ok', reason='', q_ref=q_ref, qd_ref=qd_ref, tau_ff=tau_ff, q_cmd=cmd,
                   q_meas=joints.copy(), comp=cmd - q_ref, integral=integ, leading_err_mm=lead_err)
        self.last_good = out
        self.log.append({'t': t, 'event': 'tick', 'state': self.state, 'q_ref': q_ref.tolist(), 'q_meas': joints.tolist(),
                         'comp': (cmd - q_ref).tolist(), 'leading_err_mm': lead_err})
        return out

    def _settled(self, t, joints, p_est, quat_est, W):
        err = 1e3 * abs(self.leading_end_x(p_est, quat_est, joints, W) - self.leading_end_x(self.base_pos[self.i1], self.base_quat[self.i1], self.q[self.i1], self.W_plan))
        if err <= SETTLE_MM:
            if self.settle_t0 is None:
                self.settle_t0 = t
            return (t - self.settle_t0) >= SETTLE_S
        self.settle_t0 = None
        return False
