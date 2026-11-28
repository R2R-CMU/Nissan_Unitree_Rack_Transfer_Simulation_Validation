"""Read controller estimates along the verified sensor-only production replay."""
import json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import replay

folder = Path("sim_kitting/fullstack/results/onboard/hatch-withdraw-aj-901009688-head-rgbd-shipment")
samples = []
original_update = InspectionPolicy.update

def inspect_update(self,sample,frames):
    command = original_update(self,sample,frames)
    if self.order_index == 1 and self.phase == "enter":
        samples.append({"sim_seconds": self.clock, "axis_x_m":float(self.pose_estimate[0]),
            "mapped_xy":self.nav.pose[:2].tolist(), "yaw":float(self.nav.pose[2]),
            "drive_request":self.cmd.tolist(), "camera_fix_age":float(self.clock-self.nav.last_fix),
            "progress_m":float(np.clip(self.pose_estimate[0]+.20,0,.215)),
            "tags":list(self.nav.tag_ids)})
    return command

InspectionPolicy.update = inspect_update
checked = replay(folder)
assert checked["passed"] and checked["max_command_delta"] == 0
eligible=[s for s in samples if s["sim_seconds"]-samples[0]["sim_seconds"]>3.]
def triplet(k):
    vals=[s[k] for s in eligible]
    return [min(vals),float(np.median(vals)),max(vals)]
report={"source":9,"observed":True,"ticks_after_3s_in_enter":len(eligible),
        "to_leave_enter":"travel > 0.175 m after 3 simulated seconds; current source-rack x estimate + 0.20 m, clamped to [0,0.215]",
        "travel_min_median_max_m":triplet("progress_m"),"rack_fix_age_min_median_max_seconds":triplet("camera_fix_age"),
        "first":samples[0],"nearest":max(eligible,key=lambda s:s['progress_m']),"last":samples[-1]}
print(json.dumps(report,indent=2))
