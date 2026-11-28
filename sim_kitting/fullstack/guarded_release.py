"""Keep a hatch in the right hand if the wrist camera cannot verify its position and angle."""

import numpy as np

from .compact_trials import GuidedPocketTrial
from .physics import rz
from .physics_flange import read_pose


class GuardedReleaseTrial(GuidedPocketTrial):
    def __init__(self, *args, **kwargs):
        self.recovering_hatch = False
        self.guard_unit = None
        self.release_retries = 0
        super().__init__(*args, **kwargs)

    def _face_observation(self):
        tcp = self.data.site("grasp_center")
        return read_pose(
            self.model,
            self.data,
            self.part_type,
            tcp.xpos,
            tcp.xmat.reshape(3, 3),
            (-0.12, -0.068, -0.052),
        )

    def _release_measurement(self):
        pose = self._face_observation()
        if pose is not None:
            residual = self.place_rotation.T @ rz(self.map_yaw) @ pose[1]
            angle = np.rad2deg(
                np.arccos(np.clip((np.trace(residual) - 1.0) / 2.0, -1.0, 1.0))
            )
            return self._in_map(pose[0]), float(angle), "wrist depth"
        last = self.flange_servo
        if last.last is not None and self.data.time - last.last_fix < 0.24:
            return last.last, last.error, "recent wrist depth"
        return None, None, "no current wrist depth"

    def _move_hand(self, point, duration):
        if self.recovering_hatch and self.phase == "preinsert":
            point = self.guard_start + np.array([-0.26, 0.0, 0.012])
            duration = 2.3
        return super()._move_hand(point, duration)

    def _goto(self, phase):
        if getattr(self, "part_type", None) != "upper_hatch_finisher":
            return super()._goto(phase)
        if self.guard_unit != self.part_name:
            self.release_retries = 0
            self.recovering_hatch = False
            self.guard_unit = self.part_name

        if phase == "insert" and self.recovering_hatch and self.phase == "preinsert":
            if self.pose_estimate[0] > -0.145 or self.stage_age < 2.45:
                if self.stage_age < 7.5:
                    return
                self.recovering_hatch = False
                return self._handoff("wrist_could_not_clear_pocket")
            pose = self._inspect_held()
            self.recovering_hatch = False
            if pose is None or not self._bilateral():
                return self._handoff("grasp_not_verified_after_backout")
            self._placement_from_observation(pose)
            self.turn_attempts = 0
            return super()._goto("orient_payload")

        if phase == "open" and self.phase == "lower":
            # Give the normal optical position correction its complete time window.
            if self.seat_feedback and self._correct_seating(phase):
                return
            point, angle, source = self._release_measurement()
            err = self.dest - point if point is not None else None
            valid = (
                err is not None
                and angle <= 15.0
                and np.all(np.abs(err) <= [0.035, 0.023, 0.03])
            )
            self.events.append(
                {
                    "t": round(float(self.data.time), 3),
                    "event": "verify_before_hatch_release",
                    "source": source,
                    "angle_deg": None if angle is None else round(angle, 2),
                    "position_error_m": None if err is None else err.round(4).tolist(),
                    "accepted": bool(valid),
                }
            )
            if valid:
                # The guided correction ran immediately above. Do not run it twice.
                from .compact_job import CompactJob

                return CompactJob._goto(self, phase)
            if self.release_retries or not self._bilateral():
                return self._handoff("hatch_seating_not_verified")
            self.release_retries += 1
            self.recovering_hatch = True
            self.seat_phase = None
            self.guard_start = self._in_map(self.data.site_xpos[self.tool_id]).copy()
            self.closure = 1.0
            self.events.append(
                {
                    "t": round(float(self.data.time), 3),
                    "event": "back_out_with_hatch_to_retry",
                }
            )
            return super()._goto("preinsert")
        return super()._goto(phase)
