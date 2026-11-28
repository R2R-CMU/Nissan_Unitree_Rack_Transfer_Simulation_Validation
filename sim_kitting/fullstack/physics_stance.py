"""Double-support joint torque control during grasp and release on the same free-base G1.

Gravity and inertia require the feet to supply a feasible ground wrench. The calculated
foot wrenches are used only for inverse dynamics: MuJoCo supplies the actual foot
reactions. The controller never applies external body forces or constrains the feet.
"""
from __future__ import annotations

import mujoco
import numpy as np

from ..kitting_sim import rz


class DoubleSupport:
    phases = frozenset(('reach', 'close', 'lift', 'lower', 'open'))

    def __init__(self, job, integrator=mujoco.mj_step):
        self.job = job
        self.integrator = integrator
        self.feet = [job.model.body(s + '_ankle_roll_link').id for s in ('left','right')]
        self.base = job.model.body('pelvis').id
        self.anchors = None
        self.steps = 0
        self.max_com_offset = 0.
        self.windows = 0
        self.last_phase = None

    def __call__(self, model, data):
        if self.job.phase not in self.phases:
            self.anchors = None
        elif self.anchors is not None or len(self.job._contacts()[1]) == 2:
            self.torques(model, data)
        self.integrator(model, data)

    def torques(self, m, d):
        js = self.job
        legs = js.leg_d
        body_rot = d.xmat[self.base].reshape(3, 3)
        if self.anchors is None:
            self.anchors = d.xpos[self.feet].copy()
            # The G1 has 5 mm foot pads positioned 30 mm below the ankle.
            self.anchors[:, 2] = .035
            self.flat = rz(np.arctan2(body_rot[1, 0], body_rot[0, 0]))
            self.windows += 1
        sole_center = self.anchors.mean(axis=0) + self.flat @ np.array([.025, 0., 0.])
        horizontal_error = sole_center[:2] - d.subtree_com[self.base, :2]
        self.max_com_offset = max(self.max_com_offset,float(np.linalg.norm(horizontal_error)))
        jac_com = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, d, jac_com, self.base)
        speed = jac_com @ d.qvel
        qdd = np.zeros(m.nv)
        qdd[:2] = np.clip(12 * horizontal_error - 5 * speed[:2], -.9, .9)
        qdd[2] = 40 * (.755 - d.qpos[2]) - 7 * d.qvel[2]
        yaw_error = np.cross(body_rot.T, self.flat.T).sum(axis=0) * .5
        qdd[3:6] = 65 * (body_rot.T @ yaw_error) - 12 * d.qvel[3:6]

        jacobians, desired = [], []
        for index, foot in enumerate(self.feet):
            linear = np.empty((3, m.nv))
            angular = np.empty_like(linear)
            mujoco.mj_jacBody(m, d, linear, angular, foot)
            jac = np.vstack([linear, angular])
            mujoco.mj_jacDot(m, d, linear, angular, d.xpos[foot], foot)
            rotation = d.xmat[foot].reshape(3,3)
            err = np.r_[self.anchors[index] - d.xpos[foot],
                        np.cross(rotation.T, self.flat.T).sum(axis=0) * .5]
            desired.append(95 * err - 17 * (jac @ d.qvel) -
                           np.vstack([linear, angular]) @ d.qvel - jac @ qdd)
            jacobians.append(jac)
        J = np.vstack(jacobians)
        Jleg = J[:, legs]
        qdd[legs] = np.clip(np.linalg.solve(Jleg.T @ Jleg + .001 * np.eye(12),
                                            Jleg.T @ np.hstack(desired)), -90, 90)
        # mj_mulM has the same argument order on MuJoCo 3.3 and 3.5.
        mass_accel = np.empty(m.nv)
        mujoco.mj_mulM(m, d, mass_accel, qdd)
        required = mass_accel + d.qfrc_bias - d.qfrc_passive
        # Loading one foot more gives a physically feasible roll moment without
        # demanding fictitious high torsional friction at either sole.
        scale = np.tile([1., 1., 1., .025, .040, .025], 2)
        virtual = scale * np.linalg.lstsq(J[:, :6].T * scale, required[:6], rcond=None)[0]
        torque = (required-J.T @ virtual)[legs]
        limits = js.robot_limits[js.leg_a]
        d.ctrl[js.leg_a] = np.clip(torque, limits[:, 0], limits[:, 1])
        self.steps += 1


def _evaluate(case):
    from .physics import RackJob
    part,seed=case
    job=RackJob(part,1,1,seed,use_navigation=True)
    stance=DoubleSupport(job)
    job.step_fn=stance
    try:
        while job.status=='running':
            job.step()
        r=job.summary()
        return dict(part=part,seed=seed,success=r['success'],clean_part_passage=r['clean_success'],
                    result=r['final_phase'],placement_error_m=r['error_m'],
                    time_under_standing_control_s=stance.steps*float(job.model.opt.timestep),
                    number_of_double_support_transitions=stance.windows,
                    maximum_horizontal_com_distance_from_desired_m=stance.max_com_offset,
                    peak_single_robot_fixture_contact_n=max((x['force_n'] for x in r['peak_single_contact_forces']),default=0.))
    finally:
        job.nav.close()


if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    import json
    from .physics import RESULTS
    cases=[(part,seed) for part in ('air_duct','a_pillar_trim','sill_trim') for seed in (0,3)]
    with ProcessPoolExecutor(max_workers=2) as pool:
        rows=list(pool.map(_evaluate,cases))
    result=dict(gait='Unitree G1 recurrent walking policy',
                test='Replace gait with inverse-dynamics double support while reaching, pinching, lifting, lowering and releasing. All motion comes from motor torques and floor contact.',
                runs=rows)
    (RESULTS/'double-support.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(rows,indent=2))
