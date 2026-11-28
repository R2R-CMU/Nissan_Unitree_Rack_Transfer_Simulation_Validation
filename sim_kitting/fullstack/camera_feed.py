"""Relay measured camera frames independently of the robot control loop."""
import base64
import json
import threading
import time

ROLES = ('operator', 'developer')
VIEWS = ('wide', 'robot', 'source', 'destination', 'eye', 'head', 'grip')
DEFAULT_VIEWS = {'operator': 'wide', 'developer': 'robot'}


def write_json(path, packet):
    pending = path.with_suffix('.pending.json')
    pending.write_text(json.dumps(packet, separators=(',', ':')))
    pending.replace(path)


def publish_frames(directory, stop, emit):
    """Read each complete JPEG once, even during a pause in physics or telemetry."""
    last = {}
    while not stop.is_set():
        for role in ROLES:
            metadata = directory / f'live-{role}.json'
            try:
                raw = metadata.read_bytes()
                if raw == last.get(role):
                    continue
                info = json.loads(raw)
                filename = info.get('file', f'live-{role}.jpg')
                if '/' in filename or not filename.endswith('.jpg'):
                    continue
                picture = (directory / filename).read_bytes()
                if metadata.read_bytes() != raw or not picture.endswith(b'\xff\xd9'):
                    continue
            except (FileNotFoundError, ValueError):
                continue
            last[role] = raw
            emit(camera=role, image=base64.b64encode(picture).decode(), camera_info=info)
        stop.wait(.014)


class SpeedMeter:
    """Wall-clock simulation speed during active stepping. Exclude startup and pauses."""
    def __init__(self, sim_time):
        self.window = []
        self.reset(sim_time)
        self.total_wall = self.total_sim = 0.

    def reset(self, sim_time):
        self.previous = (time.monotonic(), sim_time)
        self.window.clear()
        self.window.append(self.previous)

    def sample(self, sim_time):
        now = time.monotonic()
        pt, ps = self.previous
        self.total_wall += now - pt
        self.total_sim += sim_time - ps
        self.previous = (now, sim_time)
        self.window.append(self.previous)
        while len(self.window) > 2 and now - self.window[1][0] > 4.:
            self.window.pop(0)
        start, initial = self.window[0]
        speed = (sim_time - initial) / max(now - start, .0001)
        return dict(real_time_factor=round(speed, 3), mean_real_time_factor=round(self.total_sim/max(self.total_wall, .0001),3),
                    active_wall_s=round(self.total_wall, 2))
