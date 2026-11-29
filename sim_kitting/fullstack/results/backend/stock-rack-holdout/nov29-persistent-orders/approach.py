"""Read the G1's own state estimate and motion commands during a prolonged rack approach."""
import json
from pathlib import Path
import sys

import numpy as np
from sim_kitting.fullstack import onboard_replay
from unittest.mock import patch

folder, output = map(Path, sys.argv[1:])
def read(path):
    return json.loads(path.read_text())

recipe = read(folder / "work-order.json")
assert recipe["options"]["inspection_recovery"] and recipe["options"]["top_receiver_recess"]

samples = []
class ObservedPolicy(onboard_replay.InspectionPolicy):
    def update(self, packet, frames):
        command = super().update(packet, frames)
        t = float(packet.time)
        if self.phase == "enter" and self.order_index > 0 and (not samples or t-samples[-1]["time"] >= .49):
            nav = self.nav
            samples.append({"time": t, "order": self.order_index+1, "age":float(self.stage_age),
                            "station":nav.active_station, "rack_x":float(self.pose_estimate[0]),
                            "base_pose":nav.pose.tolist(), "command":self.cmd.tolist(),
                            "route_available":not nav.no_route, "at_goal":bool(nav.at_goal),
                            "escaping":bool(nav.escaping), "last_fix_age":float(t-nav.last_fix),
                            "route":[np.asarray(w).tolist() for w in nav.route]})
        return command

with patch.object(onboard_replay, "InspectionPolicy", ObservedPolicy):
    replay = onboard_replay.replay(folder)
assert replay["passed"] and replay["max_command_delta"] == 0
output.write_text(json.dumps({"run":folder.name, "ticks":replay["ticks"], "samples":samples}, indent=2)+"\n")
