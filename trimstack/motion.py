"""Stationary right-hand manipulation in simulation, driven by encoder and IMU feedback.

The policy has a separate empty-cell kinematics model. It cannot read contact
arrays or object poses from the simulation. A pull ends in a hold for independent
visual verification. An obstruction or opposed finger effort alone is never
a successful pickup. The entire base pose at docking is a navigation estimate.
"""
import json
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np


@lru_cache(maxsize=3)
def _layout(root):
    reach = json.loads((root / 'reach.json').read_text())
    scene = json.loads((root / 'scene.json').read_text())
    return ({s['id']: s for s in reach['slots']},
            {s['id']: s for r in scene['racks'] for s in r['slots']},
            {s['id']: s for s in scene['parts']})


@lru_cache(maxsize=3)
def _model(root):
    return mj.MjModel.from_xml_path(str(root / 'approach.xml'))


def dock_qpos(root, slot):
    """Nominal commanded stance for an already docked robot, before observation."""
    rec = _layout(Path(root))[0][slot]
    pose = np.array(rec['qpos_at_target'], float)
    pose[36:43] = rec['arm_rad'][0]
    return pose


def observe_qpos(root, slot):
    """Initial dock with the torso looking toward the upper rows where required."""
    q = dock_qpos(root, slot)
    design = _layout(Path(root))[1][slot]
    z = design['pos'][2]
    if design['mode'] == 'hang':
        # Stand back so the wrist can clear both slings during the torso sweep.
        crouched = q[21] > .04
        q[:2] = np.asarray(design['pos'][:2]) + [-.47 if crouched else -.51,.32]
        q[21], q[23] = (-.08 if crouched else -.20), .38
    if z > 1.1:
        q[21] = -.50 if z > 1.2 else -.46
        q[23] = .38  # leave room for the unloaded left hand
        if z > 1.2:
            # Tilt the head line of sight upward without tilting the planted feet.
            m = _model(Path(root))
            d = mj.MjData(m)
            d.qpos[:] = q
            mj.mj_kinematics(m,d)
            foot = d.body('left_ankle_roll_link').xpos.copy()
            pitch = np.deg2rad(-9.)
            q[3:7] = [np.cos(pitch/2), 0., np.sin(pitch/2), 0.]
            q[[7,13]] -= pitch
            d.qpos[:] = q
            mj.mj_kinematics(m,d)
            q[:3] += foot - d.body('left_ankle_roll_link').xpos
    return q


def _rvec(R):
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, np.ascontiguousarray(R).reshape(9))
    omega = np.empty(3)
    mj.mju_quat2Vel(omega, quat, 1.)
    return omega


def _matrix(q):
    buf = np.empty(9)
    mj.mju_quat2Mat(buf, np.ascontiguousarray(q))
    return buf.reshape(3, 3)


PINCH_GEOMS = ('pad_thumb', 'pad_index', 'pad_middle')
# Turn profiles are fixed per run and recorded in config.json. They are never grasp- or part-selected.
TURN_PROFILES = {
    'baseline': dict(name='baseline', pitch=1.45, seconds=1.65),
    'pitch175': dict(name='pitch175', pitch=1.75, seconds=1.65),
    'com': dict(name='com', solve=True, seconds=1.65),
    'com_fast': dict(name='com_fast', solve=True, seconds=1.0),
    'baseline_fast': dict(name='baseline_fast', pitch=1.45, seconds=1.0),
}


def _rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.,0,0],[0,c,-s],[0,s,c]])


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c,0,s],[0,1.,0],[-s,0,c]])


class Unreachable(ValueError):
    """No collision-checked path at the selected dock."""


class _Arm:
    def __init__(self, root):
        self.m = m = _model(root)
        self.d = mj.MjData(m)
        self.stance = None
        self.strict_turn = False
        self.turn_record = None
        self.turn_realized = {}
        self.hand = m.body('right_wrist_yaw_link').id
        self.fingers = [m.joint(i).name for i in range(m.njnt - 7, m.njnt)]
        self.feet = [m.body(k+'_ankle_roll_link').id for k in ('left', 'right')]
        self.floor = m.geom('floor').id
        self.pelvis = m.body('pelvis').id
        self.ranges = m.jnt_range[30:37].T
        self.J = np.empty((6, m.nv))
        self.motor = m.actuator_trnid[:, 0]
        self.order = m.jnt_qposadr[self.motor]-7
        self.limit = m.jnt_actfrcrange[self.motor, 1].copy()
        self.kp = np.zeros(43)
        self.kd = np.zeros(43)
        for i, j in enumerate(self.motor):
            name = m.joint(j).name
            if '_hand_' in name:
                kp, kd = 10., .12
            elif '_wrist_' in name:
                kp, kd = 120., 2.5
            elif 'shoulder' in name or 'elbow' in name:
                kp, kd = 255., 9.
            elif 'ankle' in name:
                kp, kd = 650., 23.
            elif 'waist' in name:
                kp, kd = 600., 25.
            else:
                kp, kd = 800., 27.
            self.kp[i], self.kd[i] = kp, kd

    def fingers_q(self, spec):
        q = np.array([spec[n] for n in self.fingers])
        if (not np.isfinite(q).all() or np.any(q < self.m.jnt_range[-7:, 0] - 1e-5)
                or np.any(q > self.m.jnt_range[-7:, 1] + 1e-5)):
            raise Unreachable('finger limit')
        return q

    def solve(self, seed, xyz, R):
        """Constrained damped least squares on the nominal robot and hand model."""
        d, m = self.d, self.m
        d.qpos[:] = seed
        low, high = self.ranges[0] + .012, self.ranges[1] - .012
        q = d.qpos[36:43]
        for k in range(55):
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            err = xyz - d.xpos[self.hand]
            omega = _rvec(R @ d.xmat[self.hand].reshape(3, 3).T)
            if np.linalg.norm(err) < .00018 and np.linalg.norm(omega) < .002:
                return d.qpos.copy()
            mj.mj_jacBody(m, d, self.J[:3], self.J[3:], self.hand)
            A = self.J[:, 35:42].copy()
            A[3:] *= .14
            e = np.r_[err, .14 * omega]
            for _ in range(7):
                dq = A.T @ np.linalg.solve(A @ A.T + .00018 * np.eye(6), e)
                stuck = ((q < low+1e-6) & (dq < 0)) | ((q > high-1e-6) & (dq > 0))
                if not np.any(stuck):
                    break
                A[:, stuck] = 0
            if np.linalg.norm(dq) < 1e-6:
                break
            q[:] = np.clip(q + dq * (.18 / max(.18, np.max(abs(dq)))), low, high)
        raise Unreachable('wrist IK')

    def ff(self, pose, weight=0., point=None):
        """Motor torque for a stationary pose with a planned load at its nominal COM."""
        d, m = self.d, self.m
        d.qpos[:] = pose
        mj.mj_forward(m, d)
        for c in d.contact:
            if self.floor not in c.geom and c.dist <= 0:
                names = [m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in c.geom]
                raise Unreachable('rack or self collision: ' + ', '.join(names))
        f = d.qfrc_bias.copy()
        mass = m.body_subtreemass[self.pelvis]
        com = d.subtree_com[self.pelvis].copy()
        if weight:
            mj.mj_jac(m, d, self.J[:3], None, point, self.hand)
            f += self.J[2] * weight * 9.81
            com = (mass*com + weight*point) / (mass+weight)
        for i, foot in enumerate(self.feet):
            y = d.xpos[foot, 1]
            y_other = d.xpos[self.feet[1-i], 1]
            normal = 9.81*(mass+weight)*(com[1] - y_other)/(y-y_other)
            if normal < 0:
                raise Unreachable('support limit')
            mj.mj_jac(m, d, self.J[:3], None, np.array([com[0], y, 0.]), foot)
            f -= self.J[2] * normal
        torque = f[self.m.jnt_dofadr[self.motor]]
        if np.any(np.abs(torque) > self.limit):
            raise Unreachable('static torque limit')
        return torque

    def bank(self, poses, masses=None, points=None):
        if masses is None:
            masses = [0.] * len(poses)
            points = [None] * len(poses)
        ff = np.array([self.ff(q, w, p) for q, w, p in zip(poses, masses, points)])
        return np.asarray(poses)[:, 7:][:, self.order], ff

    def plan(self, start, rec, part, estimate, candidate, lift_m, pull_m):
        h = estimate @ np.asarray(candidate['T_part_hand'])
        if h.shape != (4,4) or not np.isfinite(h).all() or abs(np.linalg.det(h[:3,:3])-1)>.001:
            raise Unreachable('invalid hand transform')
        open_q = self.fingers_q(candidate['open'])
        shut_q = self.fingers_q(candidate['close'])
        approach = max(.110 if self.sling else .085, float(candidate.get('approach_m', .09)))
        if approach > .22:
            raise Unreachable('approach too long at this dock')
        point = (estimate @ np.r_[part['com_m'],1])[:3]
        p, R = h[:3,3], h[:3,:3]
        # Solve from the nominal approach first, retry from the interior IK seed.
        path = None
        other = start.copy()
        other[36:43] = rec["qpos_at_target"][36:43]
        for init in [start, other]:
            try:
                q = init.copy()
                q[-7:] = open_q
                reach = []
                for dx in np.linspace(-approach, 0, 16):
                    q = self.solve(q, p+[dx,0,0], R)
                    reach.append(q)
                if np.max(np.abs(np.diff(reach, axis=0))) > .28:
                    raise Unreachable('discontinuous approach')
                pre = np.linspace(start, reach[0], 35)
                duration = max(.78, .95 * np.max(np.abs(pre[-1]-pre[0])))
                closure = np.linspace(reach[-1], np.r_[reach[-1][:-7], shut_q], 18)
                path = [('align',duration,*self.bank(pre)), ('guarded approach',1.15,*self.bank(reach)),
                        ('close',.52,*self.bank(closure)),('check grip',.22,*self.bank(closure[-1:]))]
                break
            except Unreachable as e:
                why = str(e)
                path = None
        if path is None:
            raise Unreachable(why)
        q = closure[-1]
        long_pull = pull_m > .30
        duration = 2.70 if long_pull else .95
        span = np.linspace(0.,1.,75 if long_pull else 12)
        delta = [[-pull_m*u, self.dy*min(1.,u*(4. if long_pull else 1.)), lift_m] for u in span]
        for name, seconds, relative in [
                ('lift', .6, [[0.,0.,dz] for dz in np.linspace(0.,lift_m,9 if long_pull else 8)]),
                ('withdraw', duration, delta)]:
            track = []
            for ri, dp in enumerate(relative):
                u = ri/(len(relative)-1)
                if long_pull and name == 'withdraw':
                    # Sweep the shoulders back without moving the planted feet.
                    q[19:22] = start[19:22]*(1.-u) + u*self.exit_torso
                pitch = self.pitch*(u if name == 'lift' else 1.)
                c, s = np.cos(pitch), np.sin(pitch)
                q = self.solve(q, p+dp, np.array([[c,0,s],[0,1.,0],[-s,0,c]])@R)
                track.append(q.copy())
            if np.max(np.abs(np.diff(track,axis=0))) > .28:
                raise Unreachable('discontinuous ' + name)
            # The object can still rest on the shelf. Only partly compensate its weight.
            mass = .45 * part['mass_kg']
            masses = np.linspace(0, mass, len(track)) if name=='lift' else np.full(len(track), mass)
            path.append((name,seconds,*self.bank(track,masses,point+np.asarray(relative))))
        if long_pull:
            path.append(self.turn_trim(q, part, candidate))
        path.append(('hold for visual check',7. if long_pull else .42,path[-1][2][-1:],path[-1][3][-1:]))
        return path

    def turn_trim(self, q, part, candidate):
        """Select the turn for this profile. On failure, fall back to the fixed 1.30 rad turn.

        The realized target, posture and fallback are recorded for every attempt.
        """
        profile = self.turn or TURN_PROFILES['baseline']
        posture = self.stance
        try:
            if profile.get('solve'):
                segment = self.hang(q, part, candidate, seconds=profile['seconds'], solve=True)
            else:
                segment = self.hang(q, part, candidate, pitch=profile['pitch'], seconds=profile['seconds'])
            fallback = False
        except Unreachable as exc:
            if self.strict_turn:
                raise
            reason = str(exc)
            segment = self.hang(q, part, candidate, pitch=1.30)
            fallback = True
        self.turn_record = dict(profile=profile['name'], fallback=fallback, posture=posture,
                                **({'fallback_reason': reason} if fallback else {}),
                                **self.turn_realized)
        return segment

    def _pinch_hand(self, q, candidate):
        """Pinch centroid in the wrist frame: finger pad geoms at the closed grasp posture."""
        d, m = self.d, self.m
        saved = d.qpos.copy()
        try:
            d.qpos[:] = q
            for name, value in zip(self.fingers, self.fingers_q(candidate['close'])):
                d.qpos[m.joint(name).qposadr[0]] = value
            mj.mj_kinematics(m, d)
            R = d.xmat[self.hand].reshape(3,3)
            origin = d.xpos[self.hand]
            tips = [d.geom_xpos[m.geom(g).id] for g in PINCH_GEOMS]
        finally:
            d.qpos[:] = saved
            mj.mj_kinematics(m, d)
        return np.mean([R.T@(x - origin) for x in tips], axis=0)

    def hang(self, q, part, candidate, pitch=1.45, seconds=1.65, solve=False):
        """Reduce the gravity moment after full withdrawal. Feet remain planted.

        With solve=True the target is the (pitch, roll) that puts the part centre of
        mass closest to directly below the pinch. Candidates are tried in order of
        residual offset and the first kinematically feasible turn is used. The
        target uses the planned grasp, CAD mass centre and kinematic finger posture
        only. Each turn checks the complete part box against both rack fronts. This
        is a predicted clearance, not proof of retention.
        """
        self.ff(q)
        hand = self.d.xpos[self.hand].copy()
        R = self.d.xmat[self.hand].reshape(3,3).copy()
        H = np.linalg.inv(np.asarray(candidate['T_part_hand']))
        com = np.asarray(part['com_m'])
        com_hand = H[:3,:3]@com + H[:3,3]
        pinch = self._pinch_hand(q, candidate)
        lever = com_hand - pinch
        if solve:
            ranked = []
            for p_try in np.linspace(.9, 2.3, 141):
                for r_try in np.linspace(-.6, .6, 49):
                    world = _rot_x(r_try)@_rot_y(p_try)@R@lever
                    ranked.append((float(np.linalg.norm(world[:2])), abs(r_try), p_try, r_try, float(world[2])))
            # COM must lie below the pinch (lever z < 0 in the world frame). Cap the attempts.
            ranked = sorted(x for x in ranked if x[4] < 0.)[:1200]
            if not ranked:
                raise Unreachable('no COM-under-pinch turn in range')
            last = None
            for k, (_, _, pitch_try, roll_try, _) in enumerate(ranked):
                try:
                    segment = self._turn(q, part, H, com, hand, R, lever, pitch_try, roll_try, seconds)
                except Unreachable as exc:
                    last = exc
                    continue
                self.turn_realized.update(ideal_pitch=round(float(ranked[0][2]),4), ideal_roll=round(float(ranked[0][3]),4),
                                          ideal_offset_mm=round(1000*float(ranked[0][0]),2), attempts=k+1)
                return segment
            raise last
        return self._turn(q, part, H, com, hand, R, lever, pitch, 0., seconds)

    def _turn(self, q, part, H, com, hand, R, lever, pitch, roll, seconds):
        steps = 32 if pitch <= 1.45 else int(np.ceil(32*pitch/1.45))
        half = .5*np.asarray(part['size_m'])
        poses, centers = [], []
        for u in np.linspace(0.,1.,steps):
            r = _rot_y(pitch*u)@R
            if roll:
                r = _rot_x(roll*u)@r
            x = hand + u*np.array([.05,-.04,0.])
            Q = r@H[:3,:3]
            p = x + r@H[:3,3]
            extent = np.abs(Q)@half
            if p[0]+extent[0] > -.015 or p[2]-extent[2] < .08:
                raise Unreachable('insufficient predicted clearance for turning trim')
            q = self.solve(q,x,r)
            poses.append(q.copy())
            centers.append(p + Q@com)
        if np.max(np.abs(np.diff(poses,axis=0))) > .23:
            raise Unreachable('discontinuous wrist turn')
        self.turn_realized = dict(pitch=round(float(pitch),4), roll=round(float(roll),4),
                                  seconds=seconds,
                                  end_offset_mm=round(1000*float(np.linalg.norm((r@lever)[:2])),2))
        weight = part['mass_kg']*np.linspace(.45,1.,len(poses))
        return ('turn trim downward',seconds,*self.bank(poses,weight,centers))


class Pick:
    """Motor policy for a single observed part. No simulator data handle is accepted."""
    def __init__(self, root, slot, T_world_part, candidates, *, start=None, lift_m=None, pull_m=None, turn=None):
        root = Path(root)
        self.slot = slot
        recs, slots, parts = _layout(root)
        rec = recs[slot]
        self.arm = arm = _Arm(root)
        self.initial_qpos = dock_qpos(root, slot) if start is None else np.asarray(start).copy()
        self.phase = 'settle'
        self.reason = ''
        self.done = False
        self.candidate = None
        self.rejected = []
        self.t = 0.
        self.index = 0
        self.obstruction = 0.
        self.lost = 0.
        self.grip_effort = 0.
        self.path = [('settle',.35,*arm.bank([self.initial_qpos]))]
        slot_info = slots[slot]
        part = parts[slot_info['part']]
        clearance = slot_info['size'][2] - part['size_m'][1 if slot_info['mode']=='hang' else 2]
        # Fixture-level settings for the right hand. Part data never selects a grasp ID.
        # Sling pockets need more lead-in and a small pitch to take the rear off the sling.
        arm.sling = slot_info['mode'] == 'hang'
        if turn and turn not in TURN_PROFILES:
            raise ValueError('Unknown turn profile')
        arm.turn = TURN_PROFILES[turn] if turn else None
        self.turn = None
        arm.pitch = -.05 if arm.sling else 0.
        arm.dy = .006 if arm.sling else 0.
        lift = min(.014 if arm.sling else .004, max(.001,.48*clearance)) if lift_m is None else lift_m
        full = arm.sling and self.initial_qpos[0] < -.42
        crouched = dock_qpos(root,slot)[21] > .04
        arm.exit_torso = np.array([.20,-.25,-.16] if crouched else [-.20,0.,0.])
        if pull_m is None:
            # The aperture must clear the complete trim plus an external margin.
            pull_m = (part['size_m'][0] + .0585 if full else .115) if arm.sling else .085
        if not (.0 < pull_m <= .54 and .0 < lift <= .055):
            raise ValueError('Unreachable pull or lift request')
        if T_world_part is not None:
            T = np.asarray(T_world_part,dtype=float)
            if T.shape != (4,4) or not np.isfinite(T).all():
                raise ValueError('T_world_part must be finite SE(3)')
            profile_nonbase = arm.turn is not None and arm.turn['name'] != 'baseline'
            chosen = chosen_stance = base_segments = base_record = None
            for stage in ((0, 1) if profile_nonbase else (0,)):
                arm.strict_turn = False
                arm.turn = None if stage == 0 else TURN_PROFILES[turn]
                if stage == 1 and chosen is None:
                    break
                for cand in ([chosen] if stage == 1 else candidates):
                    try:
                        ready = self.initial_qpos.copy()
                        ready[21:24] = dock_qpos(root,slot)[21:24]
                        if full:
                            ready[19:22] = [.85,.25,.46] if crouched else [.85,.30,.40]
                        elif arm.sling and ready[21] > .04:
                            # In a crouch, turn and cant the shoulder for wrist-roll clearance.
                            ready[19:21] = [-.25, -.20]
                        if slot_info['row'] == 1:
                            ready[:19] = dock_qpos(root,slot)[:19]
                        # Nearby torso poses absorb small estimated roll changes without
                        # forcing the wrist beyond its stops. Each attempt must pass the
                        # same joint, collision and loaded equilibrium checks.
                        postures = [ready[19:22].copy()]
                        if full and not crouched:
                            postures += [[.80,.21,.35],[.60,.30,.40],[.85,.25,.46],[.60,0.,.40],[.30,0.,.40],[.75,.12,.46]]
                        if full and crouched:
                            postures += [[.60,0.,.46], [.30,0.,.46], [.75,.12,.46]]
                        if stage == 1:
                            postures = [chosen_stance]
                        for stance in postures:
                            ready[19:22] = stance
                            try:
                                arm.stance = [float(x) for x in stance]
                                segments = arm.plan(ready, rec, part, T, cand, lift, pull_m)
                            except Unreachable as exc:
                                failure = str(exc)
                            else:
                                break
                        else:
                            raise Unreachable(failure)
                        if not np.allclose(ready, self.initial_qpos):
                            orient = np.linspace(self.initial_qpos, ready, 40)
                            # Keep left arm clear of the hip until the torso returns upright.
                            if slot_info['row'] == 1:
                                orient[:,23] = np.interp(np.linspace(0,1,40), [0.,.70,1.],
                                                          [orient[0,23],orient[0,23],ready[23]])
                            orient[:,3:7] /= np.linalg.norm(orient[:,3:7],axis=1,keepdims=True)
                            segments.insert(0, ('orient torso',1.55 if full else 1.4,*arm.bank(orient)))
                    except Unreachable as e:
                        if stage == 0:
                            self.rejected.append({'id':cand.get('id'),'reason':str(e)})
                    else:
                        if stage == 0:
                            chosen, chosen_stance = cand, list(arm.stance)
                            base_segments, base_record = segments, arm.turn_record
                        else:
                            self.candidate = cand
                            self.turn = arm.turn_record
                            self.path.extend(segments)
                        break
                if self.candidate is not None:
                    break
            if chosen is not None and self.candidate is None:
                # The profile turn was infeasible at the baseline posture. Keep the baseline
                # turn and mark the record, so the trial counts as a configuration mismatch.
                self.candidate = chosen
                if profile_nonbase:
                    base_record = dict(base_record, profile=TURN_PROFILES[turn]['name'], fallback=True,
                                       fallback_reason='profile turn infeasible at baseline posture; baseline turn used',
                                       **({'base_fallback_reason': base_record['fallback_reason']} if base_record.get('fallback') else {}))
                self.turn = base_record
                self.path.extend(base_segments)
        self.target, self.ff = self.path[0][2][0], self.path[0][3][0]
        self.hold_reason = ('no feasible grasp at this dock' if T_world_part is not None
                            else 'part pose unavailable') if self.candidate is None else ''

    def _finish(self,reason):
        self.phase = 'hold'
        self.done = True
        self.reason = reason

    def step(self, q, qd, imu, dt=.001):
        """Input 43 encoder angles and speeds in joint order, pelvis IMU wxyz. Returns 43 torques."""
        a = self.arm
        sensed = np.asarray(q)[a.order]
        rates = np.asarray(qd)[a.order]
        if not self.done:
            if not np.isfinite(sensed).all() or not np.isfinite(rates).all() or not np.isfinite(imu).all():
                self._finish('invalid sensor data')
                return np.zeros(43)
            if _matrix(np.asarray(imu, dtype=float))[2,2] < .94:
                self._finish('pelvis tilt limit')
            else:
                name,duration,angles,ff = self.path[self.index]
                self.phase = name
                self.t += dt
                u = min(1., self.t/duration)
                frac = (3.-2.*u)*u*u*(len(angles)-1)
                k = int(frac)
                a2 = min(k+1,len(angles)-1)
                self.target = angles[k] + (frac-k)*(angles[a2]-angles[k])
                self.ff = ff[k] + (frac-k)*(ff[a2]-ff[k])
                err = np.abs(sensed-self.target)
                # Opposing finger effort estimated solely from encoder tracking residual.
                effort = np.minimum(err[-7:] * a.kp[-7:], a.limit[-7:])
                self.grip_effort = float(min(effort[:3].max(),effort[3:].max()))
                if name=='guarded approach':
                    # Forceful early contact or unexpected tracking loss before closure.
                    self.obstruction = self.obstruction+dt if err[-7:].max()>.045 or err[29:36].max()>.09 else 0.
                    if self.obstruction>.040:
                        self._finish('early contact during approach')
                if name in ('lift','withdraw','turn trim downward','hold for visual check'):
                    self.lost = self.lost + dt if self.grip_effort < .045 else 0.
                    if self.lost>.065:
                        self._finish('opposed finger load lost')
                if not self.done and self.t>=duration:
                    if name=='check grip' and self.grip_effort < .06:
                        self._finish('no opposed finger load')
                    else:
                        self.t = 0.
                        self.index += 1
                        if self.index == len(self.path):
                            self._finish(self.hold_reason or 'visual lift confirmation required')
        return np.clip(self.ff + a.kp*(self.target-sensed) - a.kd*rates, -a.limit, a.limit)

