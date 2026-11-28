"""Replay identical onboard messages into controllers from two different physical worlds."""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from .onboard_control import OnboardJob


def check(dest,recovery=False,serial_stock=False,posture_seating=False,wide_hatch_cradle=False,
          reset_rack_velocity=False,flush_serials=False):
    # Distinct placements in the hidden world, plus a target geometrically on the floor.
    config=dict(orders=[(7,7)],sensor_profile='head-rgbd',gait='unitree',
                inspection_recovery=recovery,serial_stock=serial_stock,
                posture_seating=posture_seating,wide_hatch_cradle=wide_hatch_cradle,
                reset_rack_velocity=reset_rack_velocity,flush_serials=flush_serials)
    a = OnboardJob(seed=7, **config)
    b = OnboardJob(seed=38, **config)
    try:
        idx = b.model.joint('part_08_free').qposadr.item()
        b.data.qpos[idx:idx+3] = [-.58,-.18,.012]
        mujoco.mj_forward(b.model,b.data)
        a_xyz = a.data.body('part_08').xpos.copy()
        b_xyz = b.data.body('part_08').xpos.copy()
        def contacts(job):
            return sum(any(job.model.geom_bodyid[int(g)] == job.model.body('part_08').id for g in c.geom)
                       for c in job.data.contact[:job.data.ncon])
        delta = float(np.linalg.norm(a_xyz-b_xyz))
        assert delta>.4 and contacts(a)!=contacts(b)
        cp = [a.policy,b.policy]
        motor = a.motor_bus.read(a.data)
        frame = a.imager.capture(a.data)
        diffs = []
        tested = []
        for i in range(20):
            packet = replace(motor,time=i*.02)
            # An old frame survives in the network queue. Only the first exposure
            # is synchronized with the motor sample.
            vals = [p.update(packet,{'head':frame}) for p in cp]
            diffs.append(float(np.max(np.abs(vals[0]-vals[1]))))
        tested.append(dict(branch='initial localization and leg commands', result=cp[0].phase))
        assert cp[0].nav.valid and cp[1].nav.valid
        assert [p.nav.frames for p in cp]==[1,1]
        tested.append(dict(branch='one frozen camera image replayed on 20 motor packets',result='one accepted exposure'))
        for p in cp:
            p.clock=.4
            p._fail('source_observation_missing')
            p.clock=1.4
            p._fail('source_observation_missing')
            assert p.status=='running' and p.pending_optics
            p.pending_optics.clear()
        tested.append(dict(branch='dock tick without fresh image',result='hold and request fresh exposure'))
        # Inject only a test phase and commanded grasp, consistently in both:
        # undertravel is observable on motor encoders in either physical world.
        for p in cp:
            p.phase='close'
            p.closure=1.
        opposing = cp[0].targetq.copy()
        free = opposing.copy()
        free[cp[0].fing_a] = cp[0].hand_shut
        opposing[:] = free
        opposing[cp[0].fing_a[[1,3]]] -= .1
        for label,q,expected in [('unobstructed grasp',free,False),('opposed encoder undertravel',opposing,True)]:
            for p in cp:
                p.data.qpos[p.qadr] = q
            observed = [p._bilateral() for p in cp]
            assert observed == [expected,expected]
            tested.append(dict(branch=label, result=bool(expected)))
        # The requested pocket is out of sight in the source-camera image.
        # Both executions must ask for help even when the hidden part is moved
        # to the exact expected destination coordinates.
        from .compact_cell import world
        b.data.qpos[idx:idx+3] = world('target',b.policy.dest)
        mujoco.mj_forward(b.model,b.data)
        for p in cp:
            p.phase = 'verify_placement'
            p.phase_start = -4.
        a.data.time=1.42
        second_frame = a.imager.capture(a.data)
        cmd = [p.update(replace(motor,time=1.42),{'head':second_frame}) for p in cp]
        diffs.append(float(np.max(np.abs(cmd[0]-cmd[1]))))
        assert cp[0].phase==cp[1].phase=='placement_unverified_by_camera'
        assert cp[0].attempt_log==cp[1].attempt_log and not cp[0].attempt_log[-1]['measured_success']
        tested.append(dict(branch='release and next-part gating with hidden target pose changed',
                           result=cp[0].phase))
        assert max(diffs)==0.
        hashes = {n:hashlib.sha256(Path(__file__).with_name(n).read_bytes()).hexdigest() for n in
                  ('onboard_control.py','onboard_state.py','onboard_vision.py','onboard_part.py','onboard_isolation.py',
                   'onboard_recovery.py','onboard_labels.py','wrist_mount.py','onboard_lower_shelf.py',
                   'onboard_seating.py','onboard_seat_vision.py','onboard_fixture.py','onboard_flush.py',
                   'onboard_locomotion.py','sonic_transfer.py')}
        dest.parent.mkdir(parents=True,exist_ok=True)
        report=dict(hardware_inputs_replayed='same actual head images, encoder positions/velocities, gyro, accelerometer and time',
                    isolation='Separate policy instances and robot-only FK. Only plant B had different stock poses and floor contacts.',
                    policy_actuation_max_abs_difference=max(diffs), comparisons=len(diffs),
                    original_active_part_xyz_m=a_xyz.tolist(), altered_active_part_xyz_m=b_xyz.tolist(),
                    hidden_initial_offset_m=delta, release_changed_to_requested_slot=True,
                    branches=tested, model_sizes=dict(plant_bodies=a.model.nbody,policy_bodies=a.policy.model.nbody),
                    hashes=hashes,inspection_recovery=recovery or posture_seating,physical_serial_labels=serial_stock,
                    posture_seating=posture_seating,wide_hatch_cradle=wide_hatch_cradle,
                    reset_rack_velocity=reset_rack_velocity,flush_serials=flush_serials)
        dest.write_text(json.dumps(report,indent=2)+'\n')
        return report
    finally:
        a.close()
        b.close()


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--recovery',action='store_true')
    ap.add_argument('--serial-stock',action='store_true')
    ap.add_argument('--posture-seating',action='store_true')
    ap.add_argument('--wide-hatch-cradle',action='store_true')
    ap.add_argument('--reset-rack-velocity',action='store_true')
    ap.add_argument('--flush-serials',action='store_true')
    args=ap.parse_args()
    print(json.dumps(check(args.out,args.recovery,args.serial_stock,args.posture_seating,args.wide_hatch_cradle,
                           args.reset_rack_velocity,args.flush_serials),indent=2))
