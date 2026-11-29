"""Record the real inputs used by the S09 lift decision during exact sensor replay."""
from pathlib import Path
from unittest.mock import patch
import json
import sys
from sim_kitting.fullstack import onboard_replay as replay

folder = Path(sys.argv[1])
output = Path(sys.argv[2])
from sim_kitting.fullstack import onboard_hatch_withdrawal as hatch

install = hatch.enable_hatch_withdrawal
captures = []


def capture(policy, grip):
    original = install(policy, grip)
    decisions = []
    captures.append((policy, decisions))
    old = policy._check_lift
    inspect = policy._inspect_held
    bilateral = policy._bilateral
    call = None

    def observed_pose():
        acquired = inspect()
        if call is not None:
            call['image_time'] = None if policy.part_exposure is None else float(policy.part_exposure)
            call['has_pose'] = acquired is not None
            if acquired is not None and policy.initial_object is not None:
                call['estimated_lift_mm'] = float((acquired[0][2]-policy.initial_object[2])*1000)
        return acquired

    def measured_opposition():
        ok = bilateral()
        if call is not None:
            call['bilateral_when_consulted'] = bool(ok)
        return ok

    def review():
        nonlocal call
        if policy.orders[policy.order_index]['serial'] != 'part_09':
            return old()
        call = dict(t=float(policy.clock), initial_reference=policy.initial_object is not None,
                    image_time=None if policy.part_exposure is None else float(policy.part_exposure))
        try:
            passed = old()
            call['passed'] = bool(passed)
            decisions.append(call)
            return passed
        finally:
            call = None

    policy._check_lift = review
    policy._inspect_held = observed_pose
    policy._bilateral = measured_opposition
    return original


with patch.object(hatch, 'enable_hatch_withdrawal', capture):
    check = replay.replay(folder)
p, decisions = captures[0]
assert check['max_command_delta'] == 0 and decisions
readout = dict(replay=check, s09_lift_checks=decisions, support_checks=p.hatch_receiver_evidence,
               postsettle_checks=p.hatch_seat_evidence)
output.write_text(json.dumps(readout,indent=2)+'\n')
