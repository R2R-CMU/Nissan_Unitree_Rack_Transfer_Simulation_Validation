"""Durable per-run events recorded independently of browser connections."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import threading
import time


def worker_active(folder):
    try:
        with (folder / "worker-started.json").open("rb") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
    except FileNotFoundError:
        pass
    return False


def append_records(path, rows):
    if not rows:
        return
    def scalar(value):
        if hasattr(value, "item"):
            return value.item()
        raise TypeError(f"Unsupported history value {type(value).__name__}")
    data = "".join(json.dumps(r, separators=(",", ":"), allow_nan=False, default=scalar) + "\n" for r in rows)
    with Path(path).open("a", encoding="utf-8") as log:
        log.write(data)
        log.flush()
        os.fsync(log.fileno())


def lifecycle(folder, status, action=None, reason=None, sim_seconds=None):
    row = {"kind": "lifecycle", "status": status, "wall_time": time.time()}
    if action:
        row["action"] = action
    if reason:
        row["reason"] = reason
    if sim_seconds is not None:
        row["sim_seconds"] = float(sim_seconds)
    append_records(folder / "lifecycle.jsonl", [row])


class OnboardProgress:
    """Observe the frozen worker's atomic progress file and recover exact terminal phases."""
    def __init__(self, folder):
        self.folder = Path(folder)
        self.path = self.folder / "controller-events.jsonl"
        self.last_stat = None
        self.last_pose = None
        self.last_pose_time = -1.
        self.last_pose_phase = None
        self.previous = None
        self.seen = set()
        self.seq = 0
        if self.path.exists():
            for line in self.path.read_text().splitlines():
                try:
                    record = json.loads(line)
                except ValueError:
                    continue
                self.seq = max(self.seq, record.get("seq", 0))
                self.seen.add(self.key(record))
                self.previous = (record.get("phase"), record.get("source"), record.get("destination"))

    @staticmethod
    def key(row):
        return row.get("phase"), round(float(row.get("sim_seconds", 0)), 3)

    def write(self, row):
        key = self.key(row)
        if key not in self.seen:
            row.update(seq=self.seq + 1, kind="phase", wall_time=time.time())
            append_records(self.path, [row])
            self.seq += 1
            self.seen.add(key)

    def sample(self):
        self.sample_pose()
        source = self.folder / "progress.json"
        try:
            stat = source.stat()
            stamp = (stat.st_ino, stat.st_mtime_ns)
            if stamp == self.last_stat:
                return
            data = json.loads(source.read_text())
        except (OSError, ValueError):
            return
        if not data.get("phase"):
            return
        state = (data["phase"], data.get("source"), data.get("destination"))
        # The terminal progress file omits cell IDs. Preserve the original
        # source/destination on that phase without creating a duplicate event.
        if state != self.previous and not (self.previous and state[0] == self.previous[0] and state[1:] == (None, None)):
            self.write({**data, "source_stream": "progress"})
        self.previous, self.last_stat = state, stamp

    def sample_pose(self):
        # The spectator output is a one-way copy of already computed poses. This
        # archive cannot affect the control process or satisfy a scoring gate.
        path = self.folder / "observer" / "pose.json"
        try:
            stat = path.stat()
            stamp = (stat.st_ino, stat.st_mtime_ns)
            if self.last_pose == stamp:
                return
            packet = json.loads(path.read_text())
        except (OSError, ValueError):
            return
        self.last_pose = stamp
        t, phase = packet.get("sim_s"), packet.get("phase")
        if not isinstance(t, (int, float)) or not isinstance(packet.get("qpos"), list):
            return
        if phase == self.last_pose_phase and t < self.last_pose_time + .20 and not packet.get("terminal"):
            return
        append_records(self.folder / "observer-poses.jsonl", [packet])
        self.last_pose_time, self.last_pose_phase = t, phase

    def complete(self):
        path = self.folder / "trajectory.npz"
        if not path.is_file():
            # The older frozen workers commit exposure timestamps only at close.
            # Retain resulting images under their original names, without inventing times.
            from .camera_feed import write_json
            camera_folder = self.folder / "sensors"
            media = sorted(
                item.name for item in camera_folder.glob("*")
                if item.is_file() and (item.suffix == ".png" or item.name.endswith("-depth.npy.npz"))
            )
            write_json(self.folder / "capture-recovery.json", {
                "trajectory_complete": False,
                "exposure_index_available": (camera_folder / "exposures.json").is_file(),
                "raw_files": media,
                "observer_poses_available": (self.folder / "observer-poses.jsonl").is_file(),
            })
            return
        import numpy as np
        with np.load(path, allow_pickle=False) as trace:
            times, phases = trace["time"], trace["phase"]
            if not len(times):
                return
            order = trace["order_index"] if "order_index" in trace else np.zeros(len(times), dtype=int)
            indices = np.flatnonzero(np.r_[True, (phases[1:] != phases[:-1]) | (order[1:] != order[:-1])])
            src = trace["source_slot"] if "source_slot" in trace else None
            dst = trace["target_slot"] if "target_slot" in trace else None
            # The frozen runner publishes progress both at transitions and once per second.
            # If a live observer attached late, exact timestamps here have priority in the UI.
            for i in indices:
                row = {"phase": str(phases[i]), "sim_seconds": round(float(times[i]), 3), "source_stream": "trajectory"}
                if src is not None: row["source"] = int(src[i]) + 1
                if dst is not None: row["destination"] = int(dst[i]) + 1
                self.write(row)


@contextmanager
def observe_onboard_progress(folder):
    observer = OnboardProgress(folder)
    stop = threading.Event()
    def watch():
        while not stop.is_set():
            observer.sample()
            stop.wait(.025)
    thread = threading.Thread(target=watch, name="onboard-progress-history", daemon=True)
    thread.start()
    try:
        yield
    finally:
        stop.set()
        thread.join()
        observer.sample()
        observer.complete()
