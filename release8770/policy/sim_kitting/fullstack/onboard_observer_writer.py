"""One-way, latest-state output for an external spectator renderer."""
import json
import os
from pathlib import Path
import time


class ObserverPose:
    def __init__(self, run):
        self.folder = Path(run) / "observer"
        self.folder.mkdir(exist_ok=True)
        self.path = self.folder / "pose.json"
        self.pending = self.folder / ".pose.tmp"
        self.next_wall = 0.0
        self.last_phase = None
        self.sequence = 0

    def publish(self, sim_time, recorded_qpos, phase, unit, terminal=False):
        now = time.monotonic()
        if now < self.next_wall and phase == self.last_phase and not terminal:
            return
        self.next_wall, self.last_phase = now + 1 / 25, phase
        self.sequence += 1
        packet = dict(sequence=self.sequence, sim_s=sim_time, wall_s=time.time(),
                      phase=phase, unit=unit, qpos=recorded_qpos.tolist(), terminal=terminal)
        # Only the renderer reads this channel. Slow viewers skip intermediate poses.
        try:
            self.pending.write_text(json.dumps(packet, separators=(",", ":")))
            os.replace(self.pending, self.path)
        except OSError:
            # The scored physics run remains independent of spectator availability.
            pass
