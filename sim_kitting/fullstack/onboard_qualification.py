"""Repeat the sensor-boundary test on the exact controller revision to be published."""
import argparse
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

from .onboard_control import OnboardJob
from .onboard_trials import HERE, PROFILES, dump, fingerprints, policy_options
from .sonic_rack import SonicRackLocomotion


def verify(profile):
    # These are counterfactual tests. Only the physical worlds and scorer can see this perturbation.
    options=policy_options()
    a=OnboardJob(orders=[(7,7)],seed=0,sensor_profile=profile,**options)
    b=OnboardJob(orders=[(7,7)],seed=1,sensor_profile=profile,**options)
    try:
        plant=a.model
        bodies=[plant.body(f'part_{i:02d}').id for i in range(1,16)]
        assert plant.neq==0 and plant.nmocap==0
        assert np.all(plant.body_mass[bodies]>0) and np.all(plant.body_jntnum[bodies]==1)
        assert np.all(plant.jnt_type[plant.body_jntadr[bodies]]==mujoco.mjtJoint.mjJNT_FREE)
        assert all(plant.jnt_bodyid[j] not in bodies for j in plant.actuator_trnid[:,0])
        if options['flush_serials']:
            from .onboard_flush import COLOUR_MARK, FlushSerialVision
            names=[plant.geom(i).name or '' for i in range(plant.ngeom)]
            assert not any(COLOUR_MARK.fullmatch(name) for name in names)
            assert {name for name in names if name.startswith('stock_label_')} == {
                f'stock_label_{number}' for number in range(400,475)}
            assert all(isinstance(job.policy.vision,FlushSerialVision) for job in (a,b))
            if options['metric_serials']:
                from .onboard_rgbd_serial import DepthSerialReader
                assert all(isinstance(job.policy.vision.serial_reader,DepthSerialReader) for job in (a,b))
        address=b.model.joint('part_08_free').qposadr.item()
        b.data.qpos[address:address+3]=[-.70,-.20,.001]
        b.data.qpos[:2]+=[.4,-.22]
        mujoco.mj_forward(b.model,b.data)
        motor=a.motor_bus.read(a.data)
        frames={'head':a.imager.capture(a.data,'head')}
        if profile=='head-wrist-rgbd':frames['wrist']=a.imager.capture(a.data,'wrist')
        assert (frames['head'].depth is None)==(profile=='head-rgb')
        assert (len(frames)==2)==(profile=='head-wrist-rgbd')
        policies=(a.policy,b.policy)
        for p in policies:
            assert all(not (p.model.body(i).name.startswith('part_') or 'cart' in p.model.body(i).name)
                       for i in range(p.model.nbody))
        largest=0.
        for i in range(22):
            values=[p.update(replace(motor,time=i*.02),frames) for p in policies]
            largest=max(largest,float(np.max(abs(values[0]-values[1]))))
            assert policies[0].phase==policies[1].phase and policies[0].status==policies[1].status
        # The SONIC motion tracker sees only the robot's dead-reckoned FK and motor/IMU data.
        # Exercise its aisle branch even if the physical trial stops before crossing.
        for p in policies:
            p.phase='carry'
            SonicRackLocomotion.command(p.tracker,np.array([.20,0.,0.]))
            assert p.tracker.tracker.calls>0
        largest=max(largest,float(np.max(abs(a.policy.targetq-b.policy.targetq))))
        # Put only hidden B's trim in the requested pocket. Identical camera data must still reject release.
        b.data.qpos[address:address+3]=[-.12,2.06,.98]
        mujoco.mj_forward(b.model,b.data)
        for p in policies:
            p.phase='verify_placement';p.phase_start=-5.;p.stage_age=5.;p.release_samples=[]
            p._verify()
        assert a.policy.phase==b.policy.phase=='placement_unverified_by_camera'
        assert largest<1e-8
        return dict(profile=profile,identical_motor_commands=True,max_command_delta=largest,
                    samples=22,policy_has_workpiece_bodies=False,unseen_release_rejected=True,
                    free_workpieces=len(bodies),mocap_bodies=plant.nmocap,equality_constraints=plant.neq,
                    head_contains_depth=frames['head'].depth is not None,wrist_supplied='wrist' in frames)
    finally:
        a.close();b.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=HERE/'results/onboard-audit.json')
    args=parser.parse_args()
    evidence=[verify(p) for p in PROFILES]
    dump(args.out,dict(passed=True,profiles=evidence,source_hashes=fingerprints(),policy_options=policy_options(),
                       scope='Runtime actuator parity under hidden part and robot translations with fixed camera/encoder/IMU inputs. Work-order release still requires visual confirmation.'))
    print('Verified camera profiles:', ', '.join(PROFILES))


if __name__=='__main__':main()
