"""Run the team's Robot Line Assistant against the local MuJoCo kitting world."""

from __future__ import annotations

import argparse
import datetime as dt
import io
import json
import math
import os
import queue
import re
import sys
import sqlite3
import threading
import time
import uuid
from collections import OrderedDict
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from PIL import Image

from sim_kitting.fullstack.recordings import MOVIE_ROUTE, POSTER_ROUTE, curated_poster, movie_path
from sim_kitting.fullstack import onboard_portal, run_history
from sim_kitting.kitting_sim import FAULTS, PART_TYPES, KittingSim, register_part

STATIC = Path(__file__).resolve().parent / "static"
FILES = {
    "/": ("whole-body.html", "text/html; charset=utf-8"),
    "/bench": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/whole-body": ("whole-body.html", "text/html; charset=utf-8"),
    "/whole-body.js": ("whole-body.js", "application/javascript; charset=utf-8"),
    "/whole-body.css": ("whole-body.css", "text/css; charset=utf-8"),
    "/onboard": ("onboard.html", "text/html; charset=utf-8"),
    "/onboard.css": ("onboard.css", "text/css; charset=utf-8"),
    "/onboard.js": ("onboard.js", "application/javascript; charset=utf-8"),
    "/history": ("history.html", "text/html; charset=utf-8"),
    "/history.js": ("history.js", "application/javascript; charset=utf-8"),
    "/history.css": ("history.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "application/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}
LABELS = {"air_duct": "Air duct", "a_pillar_trim": "A-pillar trim", "sill_trim": "Sill trim"}
BUILTINS = tuple(LABELS)
LABELS["ribbed_cover"] = "Ribbed cover"
PART_LIMITS = {"length_mm": [24, 56], "width_mm": [70, 180], "height_mm": [64, 112], "mass_g": [25, 2000]}
BENCHMARK = Path(__file__).resolve().parents[1] / "evaluation" / "results" / "summary.json"
WALK_REPLAY = Path(__file__).resolve().parents[1] / "media" / "walking-carry.mp4"
TOP_RACK_REPLAYS = {
    "/media/top-hatch-full-transfer.mp4": "onboard-top-pockets/source-pinch/film/G1-S03-to-D03.mp4",
    "/media/top-b-pillar-development.mp4": "upper-b-pillar-s02-d03/native/S02-D03-development-contact-blocked.mp4",
    "/media/top-hatch-placement.mp4": "onboard-top-pockets/receiver-comparison/confirmed-placement.mp4",
}
SAMPLE = Path(__file__).resolve().parents[1] / "demonstrations" / "examples" / "three_part_job.json"
TAUGHT_GRASP = SAMPLE.parent / "taught_grasp.json"
TERMINAL = {"completed", "failed", "needs_operator", "stopped", "estopped"}


def now():
    return dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")


def plain(value):
    """Convert scientific Python scalars/arrays for standards-compliant JSON."""
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def encoded(data):
    return json.dumps(plain(data), allow_nan=False, separators=(",", ":")).encode()


def in_slot(row, sim):
    if "xyz" not in row:
        return True
    center = sim.slot_center(row["rack"], row["slot"], row["part_type"])
    return math.dist(row["xyz"], center) <= 0.05


def integer(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be a whole number from {minimum} to {maximum}.")
    return value


class Journal:
    def __init__(self, directory):
        self.path = Path(directory).expanduser().resolve()
        self.path.mkdir(mode=0o700, parents=True, exist_ok=True)
        lock_path = self.path / ".operator.lock"
        lock_path.touch(mode=0o600, exist_ok=True)
        self.lock = lock_path.open("r+b")
        try:
            if os.name == "nt":
                import msvcrt

                if lock_path.stat().st_size == 0:
                    self.lock.write(b"0")
                    self.lock.flush()
                self.lock.seek(0)
                msvcrt.locking(self.lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as exc:
            self.lock.close()
            raise RuntimeError("Another simulator console is using this history directory.") from exc
        db_path = self.path / "history.sqlite3"
        db_path.touch(mode=0o600, exist_ok=True)
        if os.name != "nt":
            db_path.chmod(0o600)
        self.db = sqlite3.connect(db_path)
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.executescript("""
        CREATE TABLE IF NOT EXISTS parts (
          id TEXT PRIMARY KEY, label TEXT UNIQUE COLLATE NOCASE NOT NULL, config TEXT NOT NULL
        );
        CREATE TABLE IF NOT EXISTS runs (
          id TEXT PRIMARY KEY, started TEXT NOT NULL, ended TEXT, part TEXT NOT NULL,
          job TEXT NOT NULL, status TEXT NOT NULL, seconds REAL, snapshot TEXT
        );
        CREATE TABLE IF NOT EXISTS events (
          id INTEGER PRIMARY KEY, timestamp TEXT NOT NULL, run_id TEXT, kind TEXT NOT NULL, message TEXT NOT NULL
        );
        """)
        for key, label, config in self.db.execute("SELECT id,label,config FROM parts"):
            register_part(**json.loads(config))
            LABELS[key] = label
        self.db.execute("UPDATE runs SET ended=?, status='interrupted' WHERE ended IS NULL", (now(),))
        self.db.commit()
        self.log(None, "system", "Simulation console opened.")

    def register(self, body):
        key, label = body.get("part_type"), body.get("label")
        if not isinstance(key, str) or not re.fullmatch("[a-z][a-z0-9_]{1,47}", key):
            raise ValueError(
                "Use 2–48 lowercase letters, digits or underscores for the part ID. Start with a letter."
            )
        if (
            not isinstance(label, str)
            or not label.strip()
            or len(label.strip()) > 48
            or not label.isprintable()
        ):
            raise ValueError("Choose a readable part name of 1–48 characters.")
        label = label.strip()
        if key in PART_TYPES or label.casefold() in (name.casefold() for name in LABELS.values()):
            raise ValueError("That ID or part name is already in the catalog.")
        values = []
        for name, (lo, hi) in PART_LIMITS.items():
            v = body.get(name)
            if type(v) not in (float, int) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError(f"{name.replace('_', ' ')} must be between {lo} and {hi}.")
            values.append(v)
        color = body.get("color")
        if not isinstance(color, str) or not re.fullmatch("#[0-9a-fA-F]{6}", color):
            raise ValueError("Choose a part color.")
        rgb = [int(color[i : i + 2], 16) / 255 for i in (1, 3, 5)]
        profile = body.get("base_profile")
        if profile not in BUILTINS:
            raise ValueError("Choose one of the three built-in part shapes.")
        config = {
            "part_type": key,
            "half_dimensions_m": [v / 2000 for v in values[:3]],
            "mass_kg": values[3] / 1000,
            "color_rgb": rgb,
            "base_profile": profile,
        }
        with self.db:
            self.db.execute(
                "INSERT INTO parts(id,label,config) VALUES(?,?,?)", (key, label, encoded(config).decode())
            )
            register_part(**config)
        LABELS[key] = label

    def log(self, run_id, kind, message):
        self.db.execute(
            "INSERT INTO events(timestamp,run_id,kind,message) VALUES (?,?,?,?)",
            (now(), run_id, kind, message),
        )
        self.db.commit()

    def start(self, job):
        key = uuid.uuid4().hex
        self.db.execute(
            "INSERT INTO runs(id,started,part,job,status) VALUES(?,?,?,?,?)",
            (key, now(), job["part"], encoded(job).decode(), "running"),
        )
        self.db.commit()
        return key

    def finish(self, key, status, snapshot):
        self.db.execute(
            "UPDATE runs SET ended=?, status=?, seconds=?, snapshot=? WHERE id=? AND ended IS NULL",
            (
                now(),
                status,
                snapshot.get("cycle_time_s", snapshot.get("sim_time", 0)),
                encoded(snapshot).decode(),
                key,
            ),
        )
        self.db.commit()

    def history(self, workcell):
        runs = [
            {
                "id": row[0],
                "started": row[1],
                "ended": row[2],
                "part": row[3],
                "job": json.loads(row[4]),
                "status": row[5],
                "seconds": row[6],
                "snapshot": json.loads(row[7] or "{}"),
            }
            for row in self.db.execute(
                "SELECT id,started,ended,part,job,status,seconds,snapshot FROM runs "
                "WHERE COALESCE(json_extract(job,'$.workcell'),'bench')=? ORDER BY started DESC LIMIT 200",
                (workcell,),
            )
        ]
        events = [
            {"id": r[0], "time": r[1], "run_id": r[2], "kind": r[3], "message": r[4]}
            for r in self.db.execute(
                "SELECT e.id,e.timestamp,e.run_id,e.kind,e.message FROM events e LEFT JOIN runs r ON r.id=e.run_id "
                "WHERE e.run_id IS NULL OR COALESCE(json_extract(r.job,'$.workcell'),'bench')=? "
                "ORDER BY e.id DESC LIMIT 250",
                (workcell,),
            )
        ]
        return {"runs": runs, "events": events}

    def close(self):
        self.db.close()
        self.lock.close()


@dataclass
class Request:
    body: dict
    done: threading.Event = field(default_factory=threading.Event)
    reply: tuple = (500, b"{}")


class Console:
    def __init__(
        self,
        journal,
        speed=1,
        render=True,
        workcell="industrial",
        grasp_profile="commissioned",
        transport="supported",
    ):
        self.journal, self.speed, self.workcell = journal, speed, workcell
        self.grasp_profile = grasp_profile
        self.transport = transport
        self.benchmark_path = (
            BENCHMARK if workcell == "industrial" else BENCHMARK.parent / workcell / "summary.json"
        )
        self.benchmark_mtime = None
        self.benchmark_available = False
        self.benchmark_payload = b""
        self.render_enabled = render
        self.commands = queue.Queue(maxsize=100)
        self.cache_lock = threading.Lock()
        self.public = b"{}"
        self.frame = b""
        self.frame_id = 0
        self.camera = "overview" if workcell == "bench" else "factory_view"
        self.camera_error = "" if render else "3D camera disabled on this server."
        self.cache = OrderedDict()
        self.jobs = []
        self.stock = []
        self.kit_started = False
        self.order_error = None
        self.recipe_source = None
        self.current = None
        self.sim = None
        self.run_id = None
        self.latch = False
        self.history = self.journal.history(self.workcell)
        self.snapshot = {}
        self.event_cursor = 0
        self.phase = ""
        self.next_at = None
        self.changed = True
        self.kpis = session_kpis(self.journal.db, self.workcell, self.transport, self.grasp_profile)
        self.last_tick = time.monotonic()
        self.last_frame = 0.0
        self.auto = False
        self.add_job({"part": PART_TYPES[0], "seed": 1})
        self.load(self.jobs[0])
        self.publish()

    def make_job(self, body):
        part = body.get("part", PART_TYPES[0])
        fault = body.get("fault")
        if part not in PART_TYPES or (fault is not None and fault not in FAULTS):
            raise ValueError("Choose a supported part and test condition.")
        seed = integer(body.get("seed", 1), "Seed", 0, 4294967295)
        source = integer(body.get("source_slot", 0), "Source slot", 0, 2)
        target = integer(body.get("target_slot", 0), "Target slot", 0, 2)
        job = {
            "id": uuid.uuid4().hex,
            "part": part,
            "seed": seed,
            "fault": fault,
            "source_slot": source,
            "target_slot": target,
            "workcell": self.workcell,
            "status": "queued",
        }
        return job

    @staticmethod
    def validate_kit(jobs):
        if len(jobs) > 3:
            raise ValueError("A kit holds three parts. Clear the queue to build another kit.")
        for slot_key, name in (("source_slot", "source rack"), ("target_slot", "assembly fixture")):
            slots = [j[slot_key] for j in jobs]
            if len(set(slots)) != len(slots):
                raise ValueError(f"Each part needs its own slot on the {name}.")

    def fresh_stock(self):
        return [{"rack": "source", "slot": j["source_slot"], "part_type": j["part"]} for j in self.jobs]

    def add_job(self, body):
        if self.kit_started:
            raise ValueError("Clear the current kit before building another one.")
        job = self.make_job(body)
        self.validate_kit([*self.jobs, job])
        self.jobs.append(job)
        self.recipe_source = None
        self.stock = self.fresh_stock()
        return job

    def load(self, job):
        active = next(
            (r for r in self.stock if r["rack"] == "source" and r["slot"] == job["source_slot"]), None
        )
        if not active or active["part_type"] != job["part"] or not in_slot(active, self.sim):
            raise ValueError("The requested part is missing from the source rack.")
        if any(r["rack"] == "target" and r["slot"] == job["target_slot"] for r in self.stock):
            raise ValueError("The requested fixture slot is occupied.")
        neighbors = [dict(row) for row in self.stock if row is not active]
        pose = {"xyz": active["xyz"], "quat": active["quat"]} if "xyz" in active else None
        simulator = KittingSim
        if self.transport == "walking":
            from sim_kitting.locomotion.coupled import CoupledSim

            simulator = CoupledSim
        upcoming = simulator(
            seed=job["seed"],
            part_type=job["part"],
            fault=job["fault"],
            source_slot=job["source_slot"],
            target_slot=job["target_slot"],
            stock=neighbors,
            initial_pose=pose,
            workcell=self.workcell,
        )
        if self.grasp_profile == "taught":
            try:
                from sim_kitting.demonstrations.video_grip import apply_to

                apply_to(upcoming, json.loads(TAUGHT_GRASP.read_text()))
            except (OSError, ImportError, KeyError, ValueError) as exc:
                upcoming.close()
                raise ValueError(f"Could not load the video-derived grasp: {exc}") from exc
        if self.sim:
            self.sim.close()
        self.sim, self.current = upcoming, job
        self.snapshot = self.observe()
        self.run_id = None
        self.phase = self.snapshot.get("phase", "")
        self.event_cursor = len(self.snapshot.get("events", []))
        self.next_at = None
        self.last_tick = time.monotonic()
        self.last_frame = 0.0
        with self.cache_lock:
            self.frame = b""
        self.changed = True

    def observe(self):
        snap = plain(self.sim.snapshot())
        truth = self.sim.truth()
        snap.update({field: truth[field] for field in ("arm_joint_speed", "base_speed", "part_speed")})
        return snap

    def log(self, kind, message):
        self.journal.log(self.run_id, kind, message)
        self.changed = True

    def start_job(self, job):
        if self.current is not job or self.snapshot.get("status") != "ready":
            self.load(job)
        self.sim.command("start")
        self.snapshot = self.observe()
        if self.snapshot.get("status") != "running":
            raise ValueError("The simulated robot did not enter its running state.")
        self.kit_started = True
        job["grasp_profile"] = self.grasp_profile
        job["transport"] = self.transport
        job["status"] = "running"
        self.run_id = self.journal.start(job)
        self.log(
            "operator",
            f"Started {LABELS.get(job['part'], job['part'])}, source slot {job['source_slot'] + 1} to fixture slot {job['target_slot'] + 1}.",
        )
        self.last_tick = time.monotonic()
        self.consume()

    def consume(self):
        self.snapshot = self.observe()
        evs = self.snapshot.get("events", [])
        for event in evs[self.event_cursor :]:
            if isinstance(event, str):
                self.log("event", event)
            elif isinstance(event, dict):
                message = event.get("message") or event.get("type")
                if message in ("command", "phase", "phase_changed"):
                    continue
                if message:
                    detail = str(event.get("reason") or event.get("fault") or "").replace("_", " ")
                    title = str(message).replace("_", " ").capitalize()
                    self.log("event", f"{title}: {detail}" if detail else title)
        self.event_cursor = len(evs)
        phase = self.snapshot.get("phase", "")
        if phase and phase != self.phase:
            self.log("phase", str(phase).replace("_", " ").capitalize() + ".")
        self.phase = phase
        status = self.snapshot["status"]
        if self.run_id and status in TERMINAL:
            self.current["status"] = status
            self.current["seconds"] = self.snapshot.get("sim_time")
            self.journal.finish(self.run_id, status, self.snapshot)
            self.log(
                "placed" if status == "completed" else "attention",
                f"{LABELS.get(self.current['part'], self.current['part'])}: {status.replace('_', ' ')}.",
            )
            self.run_id = None
            if status == "completed":
                truth = self.sim.truth()
                self.stock = [
                    *self.sim.stock_state(),
                    {
                        "rack": "target",
                        "slot": self.current["target_slot"],
                        "part_type": self.current["part"],
                        "xyz": truth["part_xyz"],
                        "quat": truth["part_quat"],
                    },
                ]
            if status == "completed" and self.auto and any(job["status"] == "queued" for job in self.jobs):
                self.next_at = time.monotonic() + 1
            elif status != "completed":
                self.auto = False

    def status(self):
        if self.latch:
            return "estop"
        if self.order_error:
            return "attention"
        if self.current not in self.jobs:
            return "idle"
        return {
            "ready": "idle",
            "completed": "complete",
            "needs_operator": "attention",
            "estopped": "stopped",
        }.get(self.snapshot.get("status"), self.snapshot.get("status", "idle"))

    def act(self, body):
        action = body.get("action")
        status = self.status()
        if action == "workcell":
            mode = body.get("workcell")
            if mode not in ("industrial", "open_tote", "bench"):
                raise ValueError("Unknown workcell.")
            if status != "idle" or self.kit_started or self.latch:
                raise ValueError("Choose the workcell before starting the kit.")
            previous = self.workcell
            previous_transport = self.transport
            self.workcell = mode
            if mode == "bench":
                self.transport = "supported"
            if self.current in self.jobs:
                try:
                    self.load(self.current)
                except Exception:
                    self.workcell = previous
                    self.transport = previous_transport
                    raise
            for job in self.jobs:
                job["workcell"] = mode
            self.benchmark_path = (
                BENCHMARK if mode == "industrial" else BENCHMARK.parent / mode / "summary.json"
            )
            self.benchmark_mtime = None
            self.camera = "overview" if mode == "bench" else "factory_view"
            self.last_frame = 0.0
            self.log("operator", "Selected " + mode.replace("_", " ") + " workcell.")
        elif action == "transport":
            transport = body.get("transport")
            if transport not in ("supported", "walking") or (
                transport == "walking" and self.workcell == "bench"
            ):
                raise ValueError("Walking-assisted carry requires a factory workcell.")
            if status != "idle" or self.kit_started or self.latch:
                raise ValueError("Select the carry mode before starting the kit.")
            old = self.transport
            self.transport = transport
            try:
                if self.current in self.jobs:
                    self.load(self.current)
            except Exception:
                self.transport = old
                raise
            self.log(
                "operator",
                "Selected walking-assisted carry." if transport == "walking" else "Selected supported carry.",
            )
        elif action == "grasp_profile":
            profile = body.get("profile")
            if profile not in ("commissioned", "taught"):
                raise ValueError("Unknown grip profile.")
            if status != "idle" or self.kit_started or self.latch:
                raise ValueError("Choose a grip before starting the kit.")
            previous = self.grasp_profile
            self.grasp_profile = profile
            try:
                if self.current in self.jobs:
                    self.load(self.current)
            except ValueError:
                self.grasp_profile = previous
                raise
            self.log(
                "operator",
                "Selected the video-derived grip."
                if profile == "taught"
                else "Selected the commissioned grip.",
            )
        elif action == "register_part":
            self.journal.register(body)
            self.log("catalog", f"Registered simulated part: {LABELS[body['part_type']]}.")
        elif action == "camera":
            camera = body.get("camera")
            if camera not in ("overview", "rack_view", "loading_view", "hand_view") and not (
                camera == "factory_view" and self.workcell != "bench"
            ):
                raise ValueError("Unknown simulator camera.")
            self.camera = camera
            self.last_frame = 0.0
        elif action == "add":
            job = self.add_job(body)
            self.load(self.current if self.current in self.jobs else job)
            self.log("order", f"Queued {LABELS.get(job['part'], job['part'])}.")
        elif action == "import_job":
            if self.latch or status in ("running", "paused"):
                raise ValueError("Stop the current job and release the emergency stop before importing.")
            doc = body.get("job")
            moves = doc.get("moves") if isinstance(doc, dict) else None
            if not isinstance(moves, list) or not 1 <= len(moves) <= 3:
                raise ValueError("A job must contain between one and three moves.")
            jobs = []
            for move in moves:
                if (
                    not isinstance(move, dict)
                    or not {"part_type", "source_slot", "target_slot"} <= move.keys()
                ):
                    raise ValueError("Each move needs a part type, source slot and target slot.")
                jobs.append(self.make_job({**move, "part": move["part_type"]}))
            self.validate_kit(jobs)
            old_jobs, old_stock = self.jobs, self.stock
            self.jobs = jobs
            self.stock = self.fresh_stock()
            try:
                self.load(jobs[0])
            except Exception:
                self.jobs, self.stock = old_jobs, old_stock
                raise
            self.kit_started = False
            self.order_error = None
            provenance = doc.get("provenance", {})
            self.recipe_source = None
            if isinstance(provenance, dict) and isinstance(provenance.get("episodes"), int):
                self.recipe_source = {
                    "episodes": max(0, provenance["episodes"]),
                    "kind": str(provenance.get("source_kind", "video"))[:70],
                }
            self.auto = False
            self.log("order", f"Imported {len(jobs)} moves from a job file.")
        elif action == "select":
            if self.latch or status not in ("idle", "complete"):
                raise ValueError("Reset the interrupted move before selecting another.")
            job = next((j for j in self.jobs if j["id"] == body.get("id") and j["status"] == "queued"), None)
            if not job:
                raise ValueError("Choose a queued trial.")
            self.load(job)
            self.jobs.remove(job)
            self.jobs.insert(0, job)
        elif action == "remove":
            job = next((j for j in self.jobs if j["id"] == body.get("id")), None)
            if self.kit_started or not job or job["status"] != "queued":
                raise ValueError("Only queued work can be removed.")
            self.jobs.remove(job)
            self.recipe_source = None
            self.stock = self.fresh_stock()
            if self.jobs:
                self.load(self.current if self.current in self.jobs else self.jobs[0])
            self.log("order", "Removed queued trial.")
        elif action == "clear_queue":
            if status in ("running", "paused", "estop"):
                raise ValueError("Stop the job before clearing the order.")
            self.jobs.clear()
            self.order_error = None
            self.stock.clear()
            self.recipe_source = None
            self.kit_started = False
            self.next_at = None
            self.auto = False
            self.log("order", "Cleared the order.")
        elif action == "start":
            if self.latch or status not in ("idle", "complete"):
                raise ValueError("Reset the interrupted move before starting.")
            job = next((j for j in self.jobs if j["status"] == "queued"), None)
            if not job:
                raise ValueError("Queue a trial first.")
            self.auto = True
            self.start_job(job)
        elif action == "stop" and self.next_at:
            self.auto = False
            self.next_at = None
            self.log("operator", "Stopped the kit between moves. Remaining parts are queued.")
        elif action in ("pause", "resume", "stop"):
            valid = {"pause": ("running",), "resume": ("paused",), "stop": ("running", "paused")}[action]
            if self.latch or status not in valid:
                raise ValueError(f"Cannot {action} while {status}.")
            self.sim.command(action)
            self.log("operator", f"Operator pressed {action.upper()}.")
            self.last_tick = time.monotonic()
            self.consume()
        elif action == "estop":
            if self.latch:
                return
            self.auto = False
            self.next_at = None
            if self.snapshot.get("status") not in TERMINAL:
                self.sim.command("estop")
            self.latch = True
            self.log("stop", "Emergency stop latched.")
            self.consume()
        elif action == "reset_estop":
            if not self.latch:
                raise ValueError("The emergency stop is already released.")
            self.latch = False
            self.log("operator", "Emergency stop released. Start a fresh trial to move.")
        elif action == "reset":
            if self.latch or status in ("running", "paused"):
                raise ValueError("Stop the task and release the emergency stop before resetting.")
            self.auto = False
            self.next_at = None
            if self.jobs and (self.order_error or all(j["status"] == "completed" for j in self.jobs)):
                self.order_error = None
                for queued in self.jobs:
                    queued["status"] = "queued"
                    queued.pop("seconds", None)
                self.stock = self.fresh_stock()
                self.kit_started = False
            elif self.current in self.jobs and self.current["status"] not in ("queued", "completed"):
                self.current["status"] = "queued"
                self.current.pop("seconds", None)
            job = next((j for j in self.jobs if j["status"] == "queued"), None)
            if not job:
                raise ValueError("Queue a trial first.")
            self.jobs.remove(job)
            self.jobs.insert(0, job)
            self.load(job)
            self.log("operator", "Reset the simulated workcell to the selected trial's initial conditions.")
        else:
            raise ValueError("Unknown operator command.")
        self.changed = True

    def update_benchmark(self):
        path = (
            BENCHMARK if self.workcell == "industrial" else BENCHMARK.parent / self.workcell / "summary.json"
        )
        if self.transport == "walking":
            path = BENCHMARK.parent / "walking" / "summary.json"
        if path != self.benchmark_path:
            self.benchmark_mtime = None
            self.benchmark_path = path
        try:
            stamp = self.benchmark_path.stat().st_mtime_ns
            if stamp != self.benchmark_mtime:
                payload = self.benchmark_path.read_bytes()
                report = json.loads(payload)
                self.benchmark_available = (
                    isinstance(report, dict)
                    and report.get("workcell") == self.workcell
                    and ((report.get("locomotion") == "coupled") == (self.transport == "walking"))
                )
                self.benchmark_payload = payload if self.benchmark_available else b""
                self.benchmark_mtime = stamp
        except (OSError, ValueError):
            self.benchmark_available = False
            self.benchmark_mtime = None
            self.benchmark_payload = b""

    def publish(self):
        if self.changed:
            self.history = self.journal.history(self.workcell)
            self.kpis = session_kpis(self.journal.db, self.workcell, self.transport, self.grasp_profile)
            self.changed = False
        self.update_benchmark()
        state = {
            "application": "r2r-kitting-console",
            "workcell": self.workcell,
            "status": self.status(),
            "phase": self.phase,
            "sim_time": self.snapshot.get("sim_time", 0),
            "simulation": self.snapshot,
            "queue": self.jobs,
            "current_id": self.current["id"] if self.current in self.jobs else None,
            "run_id": self.run_id,
            "speed": self.speed,
            "estop_latched": self.latch,
            "frame_id": self.frame_id,
            "next_move_queued": self.next_at is not None,
            "camera": self.camera,
            "camera_available": bool(self.frame),
            "camera_error": self.camera_error,
            "grasp_profile": self.grasp_profile,
            "transport": self.transport,
            "taught_grasp_available": TAUGHT_GRASP.is_file(),
            "order_error": self.order_error,
            "kit_started": self.kit_started,
            "recipe_source": self.recipe_source,
            "sample_available": SAMPLE.is_file(),
            "stock": [r | {"in_slot": in_slot(r, self.sim)} for r in self.sim.stock_state()]
            if self.current in self.jobs
            else [],
            "catalog": {
                "parts": list(PART_TYPES),
                "faults": list(FAULTS),
                "labels": LABELS,
                "part_limits": PART_LIMITS,
                "base_profiles": BUILTINS,
            },
            "benchmark_available": self.benchmark_available,
            "walking_replay_available": WALK_REPLAY.is_file(),
            "benchmark_revision": str(self.benchmark_mtime),
            "history": self.history["runs"],
            "events": self.history["events"],
        }
        state["kpis"] = self.kpis
        # The live endpoint carries the recent job summaries, not every trajectory twice.
        state["history"] = [
            {k: v for k, v in row.items() if k != "snapshot"} | {"metrics": final_metrics(row["snapshot"])}
            for row in state["history"]
        ]
        self.changed = False
        with self.cache_lock:
            self.public = encoded(state)

    def dispatch(self):
        for _ in range(12):
            try:
                request = self.commands.get_nowait()
            except queue.Empty:
                break
            try:
                rid = request.body.get("request_id")
                if rid is not None and (not isinstance(rid, str) or len(rid) > 64):
                    raise ValueError("Invalid request ID.")
                if rid and rid in self.cache:
                    previous, reply = self.cache[rid]
                    if previous != request.body:
                        raise ValueError("Request ID belongs to a different command.")
                    request.reply = reply
                    continue
                self.act(request.body)
                self.publish()
                request.reply = (200, self.public)
                if rid:
                    self.cache[rid] = (request.body, request.reply)
                    if len(self.cache) > 50:
                        self.cache.popitem(last=False)
            except (ValueError, RuntimeError) as exc:
                request.reply = (409, encoded({"error": str(exc)}))
            finally:
                request.done.set()

    def tick(self):
        self.dispatch()
        t = time.monotonic()
        elapsed = t - self.last_tick
        self.last_tick = t
        if self.next_at and t >= self.next_at and not self.latch and self.auto:
            self.next_at = None
            job = next((j for j in self.jobs if j["status"] == "queued"), None)
            if job:
                try:
                    if any(not in_slot(row, self.sim) for row in self.stock):
                        raise ValueError(
                            "A part moved out of its rack slot. Reset the kit to its initial layout."
                        )
                    self.start_job(job)
                except ValueError as exc:
                    self.auto = False
                    self.order_error = str(exc)
                    self.log("attention", self.order_error)
        if self.status() in {"running", "paused", "estop", "stopped", "attention", "failed"} and elapsed > 0:
            self.sim.step(min(elapsed, 0.12) * self.speed)
            self.consume()
        if self.render_enabled and (
            self.last_frame == 0
            or (
                self.status() in {"running", "paused", "stopped", "estop", "attention"}
                and t - self.last_frame >= 0.14
            )
            or self.phase != getattr(self, "last_frame_phase", None)
        ):
            try:
                image = Image.fromarray(self.sim.render(width=960, height=540, camera=self.camera))
                buffer = io.BytesIO()
                image.save(buffer, format="JPEG", quality=86)
                with self.cache_lock:
                    self.frame = buffer.getvalue()
                    self.frame_id += 1
                self.last_frame = t
                self.last_frame_phase = self.phase
            except Exception as exc:
                self.camera_error = f"3D camera unavailable: {exc}"
                self.render_enabled = False
        self.publish()

    def close(self):
        if self.run_id:
            self.journal.finish(self.run_id, "interrupted", self.snapshot)
        if self.sim:
            self.sim.close()


def final_metrics(s):
    fields = (
        "drops",
        "drop_count",
        "dropped",
        "intervention",
        "interventions",
        "human_interventions",
        "retries",
        "retry_count",
        "failure_detected",
        "placement_error_m",
        "grasp_success",
        "success",
        "cycle_time_s",
    )
    return {k: s[k] for k in fields if k in s}


def session_kpis(db, workcell, transport, grasp_profile):
    rows = db.execute(
        "SELECT status,seconds,snapshot FROM runs WHERE ended IS NOT NULL AND "
        "COALESCE(json_extract(job,'$.workcell'),'bench')=? AND "
        "COALESCE(json_extract(job,'$.transport'),'supported')=? AND "
        "COALESCE(json_extract(job,'$.grasp_profile'),'commissioned')=?",
        (workcell, transport, grasp_profile),
    )
    attempts = successes = interventions = drops = known_drops = 0
    durations = []
    for status, seconds, payload in rows:
        if status not in {"completed", "needs_operator", "failed"}:
            continue
        snapshot = json.loads(payload or "{}")
        attempts += 1
        successes += int(status == "completed")
        interventions += int(status == "needs_operator" or bool(snapshot.get("interventions")))
        observed_drops = next(
            (snapshot[k] for k in ("drops", "drop_count", "dropped") if k in snapshot), None
        )
        if observed_drops is not None:
            known_drops += 1
            drops += int(bool(observed_drops))
        if status == "completed" and seconds is not None:
            durations.append(seconds)
    durations.sort()
    middle = len(durations) // 2
    median = ((durations[middle] + durations[(len(durations) - 1) // 2]) / 2) if durations else None
    return {
        "attempts": attempts,
        "successes": successes,
        "interventions": interventions,
        "dropped_parts": drops,
        "drop_denominator": known_drops,
        "median_cycle_s": median,
        "training_episodes": int(grasp_profile == "taught"),
        "grasp_teaching": {"human_video": int(grasp_profile == "taught"), "teleoperation": 0},
        "gait_policy": "Pretrained Unitree gait" if transport == "walking" else None,
        "policy_device": "CPU",
        "policy": "Code as policy",
    }


class StationServer(ThreadingHTTPServer):
    # Each team browser can request several camera ranges and metrics together.
    request_queue_size = 128


class Handler(BaseHTTPRequestHandler):
    def parse_request(self):
        if not super().parse_request():
            return False
        port = self.server.server_port
        allowed = {f"127.0.0.1:{port}", f"localhost:{port}"}
        if getattr(self.server,'team_station',False):
            allowed.add(f'{self.server.server_address[0]}:{port}')
            allowed.update(f'{host}:{port_alias}' for host in ('127.0.0.1','localhost') for port_alias in (8765,8770))
        if port == 80:
            allowed.update(("localhost", "127.0.0.1"))
        if self.headers.get("Host", "").lower() not in allowed:
            self.send(403, "application/json", encoded({"error": "Open the console at its local address."}))
            return False
        return True

    def send(self, code, kind, body, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        if extra:
            for k, v in extra.items():
                self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def stream_observer(self,slug,view):
        """One low-latency connection for the newest frame of one requested angle."""
        import socket
        seq=-1
        self.connection.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,49152)
        self.connection.settimeout(1.)
        self.send_response(200)
        self.send_header("Content-Type","multipart/x-mixed-replace; boundary=r2rframe")
        self.send_header("Cache-Control","no-store")
        self.send_header("Connection","close")
        self.end_headers()
        try:
            while True:
                code,frame,headers=onboard_portal.observer_frame(slug,view,seq)
                if code==410:break
                if code==204:
                    import select
                    ready,_,_=select.select([self.connection],[],[],.008)
                    if ready and not self.connection.recv(1,socket.MSG_PEEK):break
                    continue
                seq=int(headers['X-Observer-Sequence'])
                head='--r2rframe\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(frame))+'\r\n'
                head+=''.join(k+': '+v+'\r\n' for k,v in headers.items())
                self.wfile.write((head+'\r\n').encode('ascii')+frame+b'\r\n')
                self.wfile.flush()
            self.wfile.write(b"--r2rframe--\r\n")
        except (TimeoutError,BrokenPipeError,ConnectionResetError):
            pass
        self.close_connection=True

    def stream_camera(self,role,view,run):
        """Send the newest complete worker frame. Slow readers skip intervening frames."""
        station=self.server.whole_body
        sequence=-1
        self.connection.settimeout(6.)
        self.send_response(200)
        self.send_header("Content-Type","multipart/x-mixed-replace; boundary=r2rframe")
        self.send_header("Cache-Control","no-store")
        self.send_header("Connection","close")
        self.end_headers()
        station.subscribe(run,role,view,1)
        try:
            while True:
                with station.changed:
                    def ready():
                        current=station.cameras.get('eye' if view=='eye' else role)
                        return (station.state.get('id')!=run or station.views.get(role)!=view
                                or station.state['status'] not in ('starting','running','pausing','paused','stopping')
                                or (current and current[1].get('view')==view and current[2]!=sequence))
                    if not station.changed.wait_for(ready,timeout=8):
                        import select,socket
                        readable,_,_=select.select([self.connection],[],[],0)
                        if readable and not self.connection.recv(1,socket.MSG_PEEK):break
                        continue
                    if station.state.get('id')!=run or station.views.get(role)!=view:break
                    current=station.cameras.get('eye' if view=='eye' else role)
                    if not current or current[1].get('view')!=view or current[2]==sequence:break
                    frame,info,sequence=current
                self.wfile.write(f"--r2rframe\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\nX-Sim-Seconds: {info.get('sim_s',0)}\r\n\r\n".encode('ascii'))
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
            self.wfile.write(b"--r2rframe--\r\n")
        except (BrokenPipeError,ConnectionResetError,TimeoutError):
            pass

        finally:
            station.subscribe(run,role,view,-1)

    def serve_archive_file(self, path):
        content_types={'.json':'application/json','.jsonl':'text/plain; charset=utf-8',
                       '.log':'text/plain; charset=utf-8','.npz':'application/octet-stream'}
        try:
            stream=path.open('rb')
        except FileNotFoundError:
            return self.send(404,'application/json',encoded({'error':'Record unavailable.'}))
        with stream:
            remaining=os.fstat(stream.fileno()).st_size
            self.send_response(200)
            self.send_header('Content-Length',str(remaining))
            self.send_header('Content-Type',content_types[path.suffix])
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            try:
                while remaining:
                    chunk=stream.read(min(remaining,128*1024))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining-=len(chunk)
            except (ConnectionResetError,BrokenPipeError):
                pass

    def serve_media(self,path,head=False):
        replay = WALK_REPLAY.with_name("fullstack-replay"+Path(path).suffix)
        if m:=MOVIE_ROUTE.fullmatch(path):
            replay=movie_path(WALK_REPLAY.parent,self.server.whole_body.directory,m[1],m[2])
        elif path in TOP_RACK_REPLAYS:
            replay=WALK_REPLAY.parent.parent/"fullstack/results/backend"/TOP_RACK_REPLAYS[path]
        elif m:=POSTER_ROUTE.fullmatch(path):
            replay=curated_poster(m[1])
        elif re.fullmatch(r"/media/rack-view-(wide|robot|source|destination|head|grip)\.jpg",path):
            replay=WALK_REPLAY.with_name(Path(path).name)
        elif path in ("/media/hand-proof.mp4","/media/grip-proof.jpg","/media/engineering-review.mp4"):
            replay=WALK_REPLAY.with_name(Path(path).name)
        elif path.startswith("/media/rack-order."):
            replay=WALK_REPLAY.with_name("rack-order"+Path(path).suffix)
        elif path=="/media/walking-carry.mp4":
            replay=WALK_REPLAY
        elif path.startswith("/api/whole-body/film/"):
            replay=self.server.whole_body.directory/path.rsplit("/",1)[-1]/"film.mp4"
        if replay is None or not replay.is_file():
            return self.send(404,"application/json",encoded({"error":"Recording unavailable."}))
        total=replay.stat().st_size
        start=0;end=total-1;code=200
        requested=self.headers.get("Range")
        if requested:
            match=re.fullmatch(r"bytes=(\d*)-(\d*)",requested)
            if match and any(match.groups()):
                if match[1]:
                    start=int(match[1]);end=min(end,int(match[2])) if match[2] else end
                else:
                    start=max(0,total-int(match[2]))
            else:start=total
            if start>=total or end<start:
                return self.send(416,"text/plain",b"",{"Content-Range":f"bytes */{total}"})
            code=206
        self.send_response(code)
        self.send_header("Accept-Ranges","bytes")
        self.send_header("Content-Type","image/jpeg" if replay.suffix==".jpg" else "video/mp4")
        self.send_header("Content-Length",str(end-start+1))
        self.send_header("Cache-Control","no-store")
        if code==206:self.send_header("Content-Range",f"bytes {start}-{end}/{total}")
        self.end_headers()
        if head:return
        try:
            with replay.open('rb') as stream:
                stream.seek(start);remaining=end-start+1
                while remaining:
                    chunk=stream.read(min(remaining,128*1024))
                    if not chunk:break
                    self.wfile.write(chunk);remaining-=len(chunk)
        except (BrokenPipeError,ConnectionResetError):pass

    def is_media(self,path):
        return bool(path in TOP_RACK_REPLAYS or MOVIE_ROUTE.fullmatch(path) or POSTER_ROUTE.fullmatch(path) or re.fullmatch(r"/(?:api/whole-body/film/[0-9a-f]{32}|media/rack-view-(?:wide|robot|source|destination|head|grip)\.jpg)",path) or path in ("/media/hand-proof.mp4","/media/grip-proof.jpg","/media/engineering-review.mp4","/media/rack-order.mp4","/media/rack-order.jpg","/media/whole-body.mp4","/media/whole-body.jpg","/media/walking-carry.mp4"))

    def do_HEAD(self):
        path=urlsplit(self.path).path
        if self.is_media(path):return self.serve_media(path,head=True)
        self.send(404,"text/plain",b"")

    def do_GET(self):
        path = urlsplit(self.path).path
        if getattr(self.server,'team_station',False):
            if match:=re.fullmatch(r'/api/whole-body/watch/([a-f0-9]{32})/(wide|robot|source|destination|eye|head|grip)',path):
                from sim_kitting.fullstack.watch import WatchHandler
                return WatchHandler.stream(self,match[1],match[2])
            if m:=re.fullmatch(r'/api/whole-body/last/([a-f0-9]{32})/(wide|robot|source|destination|eye|head|grip)',path):
                if urlsplit(self.path).query=='final=1':
                    from sim_kitting.fullstack.recordings import terminal_picture
                    still=terminal_picture(self.server.whole_body.directory/m[1],m[2])
                    if still:return self.send(200,'image/jpeg',still.read_bytes())
                frame=self.server.watch_feeds.frame(m[1],m[2])
                if frame:return self.send(200,'image/jpeg',frame[2])
                return self.send(404,'application/json',encoded({'error':'This camera has no frames yet.'}))
            if path=='/watch':path='/'
        if path=="/api/health":
            return self.send(200,"application/json",encoded({"application":"r2r-kitting-console"}))
        if path in ("/api/state","/api/frame.jpg","/api/benchmark") and self.server.console is None:
            self.server.bench_requested.set()
            if not self.server.bench_ready.wait(25):return self.send(503,"application/json",encoded({"error":"Bench is starting."}))
        c = self.server.console
        if path == "/api/state":
            with c.cache_lock:
                body = c.public
            self.send(200, "application/json", body)
        elif path == "/api/frame.jpg":
            with c.cache_lock:
                frame = c.frame
            self.send(200, "image/jpeg", frame) if frame else self.send(
                503, "application/json", encoded({"error": "No simulator camera frame yet."})
            )
        elif path == "/api/whole-body":
            state=self.server.whole_body.snapshot()
            if getattr(self.server,'team_station',False):
                state['shared_cameras']=self.server.watch_feeds.delivery(state.get('id'))
            self.send(200, "application/json", encoded(state))
        elif path in ("/api/whole-body/frame.jpg","/api/whole-body/eye.jpg"):
            with self.server.whole_body.lock:
                frame = self.server.whole_body.eye if path.endswith("eye.jpg") else self.server.whole_body.frame
            self.send(200, "image/jpeg", frame) if frame else self.send(404, "application/json", b"{}")
        elif m:=re.fullmatch(r"/api/whole-body/still/([0-9a-f]{32})/(operator|developer)/(wide|robot|source|destination|eye|head|grip)",path):
            with self.server.whole_body.lock:
                station=self.server.whole_body
                cam=station.cameras.get('eye' if m[3]=='eye' else m[2])
                if station.state.get('id')!=m[1] or not cam or cam[1].get('view')!=m[3]:cam=None
            if cam:self.send(200,'image/jpeg',cam[0])
            else:self.send(404,'application/json',b'{}')
        elif m:=re.fullmatch(r"/api/whole-body/live/([0-9a-f]{32})/(operator|developer)/(wide|robot|source|destination|eye|head|grip)",path):
            return self.stream_camera(m[2],m[3],m[1])
        elif path == run_history.BASE:
            params = parse_qs(urlsplit(self.path).query)
            try:
                page = int(params.get('page',['1'])[0])
                size = int(params.get('size',['20'])[0])
                if page < 1 or not 1 <= size <= 100:
                    raise ValueError
            except ValueError:
                return self.send(400,"application/json",encoded({"error":"Choose a positive page and 1 to 100 runs per page."}))
            station = self.server.whole_body
            with station.lock:
                current = {k:station.state.get(k) for k in ('id','status')}
            result = run_history.list_runs(station.directory,current,self.server.history_db,
                                           params.get('query',[''])[0],page,size,params.get('origin',['all'])[0])
            return self.send(200,"application/json",encoded(result))
        elif match:=re.fullmatch(r'/api/whole-body/history/([a-z0-9][a-z0-9_-]{0,95})(?:/file/([a-z0-9.-]+))?',path):
            station = self.server.whole_body
            if name:=match[2]:
                file = run_history.archived_file(station.directory,match[1],name)
                if file:
                    return self.serve_archive_file(file)
            else:
                with station.lock:
                    current = {k:station.state.get(k) for k in ('id','status')}
                item = run_history.detail(station.directory,current,self.server.history_db,match[1])
                if item:
                    return self.send(200,"application/json",encoded(item))
            return self.send(404,"application/json",encoded({"error":"No saved record at this address."}))
        elif path == "/api/whole-body/onboard/status":
            self.send(200,"application/json",encoded(onboard_portal.station_status()))
        elif match:=re.fullmatch(r'/api/whole-body/onboard/([a-z0-9][a-z0-9_-]{0,95})/observer/(wide|robot|source|destination|grip|eye)/stream',path):
            return self.stream_observer(match[1],match[2])
        elif match:=re.fullmatch(r'/api/whole-body/onboard/([a-z0-9][a-z0-9_-]{0,95})/observer/(wide|robot|source|destination|grip|eye)\.jpg',path):
            seq=self.headers.get('X-Last-Sequence','')
            code,payload,headers=onboard_portal.observer_frame(match[1],match[2],int(seq) if seq.isdigit() and len(seq)<12 else -1)
            self.send(code,'image/jpeg',payload,headers)
        elif match:=re.fullmatch(r'/api/whole-body/onboard/([a-z0-9][a-z0-9_-]{0,95})/live-head\.jpg',path):
            frame=onboard_portal.locate(match[1])/'live-head.jpg'
            try:
                payload=frame.read_bytes()
            except OSError:
                return self.send(404,"application/json",encoded({"error":"Waiting for the first head image."}))
            self.send(200,"image/jpeg",payload)
        elif path == "/api/whole-body/onboard":
            station=self.server.whole_body
            enabled=getattr(self.server,'team_station',False) and bool(station.gpu_blender) and 'warp' in station.commands and not station.remote
            payload=encoded(onboard_portal.report(enabled))
            headers={"Vary":"Accept-Encoding"}
            encodings={item.strip().lower() for item in self.headers.get("Accept-Encoding","").split(",")}
            if "gzip" in encodings and len(payload)>4096:
                import gzip
                payload=gzip.compress(payload,compresslevel=1,mtime=0)
                headers["Content-Encoding"]="gzip"
            self.send(200, "application/json", payload, headers)
        elif match:=re.fullmatch(r'/api/whole-body/onboard/([a-z0-9][a-z0-9_-]{0,95})/score',path):
            score=onboard_portal.locate(match[1])/'onboard-score.json'
            self.send(200,"application/json",score.read_bytes()) if score.is_file() else self.send(404,"application/json",b"{}")
        elif path == "/api/whole-body/recordings":
            from sim_kitting.fullstack.recordings import public_library
            return self.send(200,"application/json",encoded(public_library(self.server.whole_body.directory,WALK_REPLAY.parent)))
        elif path == "/api/whole-body/recording":
            path=WALK_REPLAY.with_name('rack-order-source.json')
            render=WALK_REPLAY.with_name('rack-order.render.json')
            if path.is_file() and render.is_file():
                info=json.loads(path.read_text())
                timing=json.loads(render.read_text())
                span=info.get('excerpt_sim_seconds') or timing.get('sampled_sim_time',[0,0])
                full=info.get('full_sim_seconds',0)
                self.send(200,"application/json",encoded(dict(url='/media/rack-order.mp4',
                    duration=timing.get('frames',0)/max(timing.get('frame_rate',1),1),sim_s=full,
                    excerpt=bool(span[0]>.05 or span[-1]<full-.1),speed=timing.get('playback_speed',1),
                    placed=info.get('slots_filled'),requested=info.get('order_size'),terminal=info.get('terminal_phase'))))
            else:self.send(404,"application/json",b"{}")
        elif path == "/api/whole-body/results":
            results = BENCHMARK.parents[2] / "fullstack/results/batch-qualification.json"
            self.send(200, "application/json", results.read_bytes()) if results.is_file() else self.send(200, "application/json", b"{}")
        elif path == "/api/whole-body/nissan-kpis":
            results = BENCHMARK.parents[2] / "fullstack/results/nissan-kpis.json"
            self.send(200, "application/json", results.read_bytes()) if results.is_file() else self.send(404, "application/json", b"{}")
        elif self.is_media(path):
            self.serve_media(path)
        elif re.fullmatch(r"/api/whole-body/measurements/[0-9a-f]{32}",path):
            file=self.server.whole_body.directory/path.rsplit("/",1)[-1]/"summary.json"
            if not file.is_file():return self.send(404,"application/json",b"{}")
            self.send(200,"application/json",file.read_bytes())
        elif path == "/api/sample-job":
            if not SAMPLE.is_file():
                return self.send(
                    404, "application/json", encoded({"error": "The example job has not been generated."})
                )
            self.send(200, "application/json", SAMPLE.read_bytes())
        elif path == "/api/benchmark":
            report = c.benchmark_payload
            if not report:
                return self.send(
                    404,
                    "application/json",
                    encoded({"error": "The evaluation report has not been generated."}),
                )
            self.send(200, "application/json", report)
        elif path in FILES:
            filename, mime = FILES[path]
            self.send(200, mime, (STATIC / filename).read_bytes())
        elif path == "/favicon.ico":
            self.send(204, "image/x-icon", b"")
        else:
            self.send(404, "application/json", encoded({"error": "Unknown route."}))

    def do_POST(self):
        path = urlsplit(self.path).path
        if path not in ("/api/command", "/api/whole-body/command","/api/whole-body/read-order","/api/whole-body/onboard/start"):
            return self.send(404, "application/json", encoded({"error": "Unknown route."}))
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            return self.send(
                403, "application/json", encoded({"error": "Open the local console to issue commands."})
            )
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < length <= 262144:
                raise ValueError("Expected a JSON command.")
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                raise ValueError("Expected a JSON object.")
            if path == "/api/whole-body/read-order":
                from sim_kitting.fullstack.work_order import read_order
                return self.send(200,"application/json",encoded(read_order(body.get("text"))))
            if path == "/api/whole-body/onboard/start":
                station=self.server.whole_body
                if not getattr(self.server,'team_station',False) or not station.gpu_blender or station.remote or 'warp' not in station.commands:
                    return self.send(403,"application/json",encoded({"error":"Start onboard experiments at the team's 5090 station."}))
                with station.lock:
                    if station.state.get('status') in ('starting','running','pausing','paused','stopping'):
                        raise ValueError('A team order is already running.')
                    result=onboard_portal.submit(body,os.environ.get('R2R_WARP_PYTHON',sys.executable),station.gpu_blender)
                return self.send(202,"application/json",encoded(result))
            if path == "/api/whole-body/command":
                station=self.server.whole_body
                with station.lock:
                    if body.get('action')=='start' and onboard_portal.active():
                        raise ValueError('An onboard experiment is using the workstation.')
                    result=station.command(body)
                return self.send(200, "application/json", encoded(result))
            req = Request(body)
            self.server.bench_requested.set()
            if not self.server.bench_ready.wait(25):return self.send(503,"application/json",encoded({"error":"Bench is starting."}))
            self.server.console.commands.put_nowait(req)
        except (ValueError, UnicodeDecodeError) as exc:
            return self.send(400, "application/json", encoded({"error": str(exc)}))
        except queue.Full:
            return self.send(503, "application/json", encoded({"error": "Simulator busy."}))
        if not req.done.wait(timeout=30):
            return self.send(
                503,
                "application/json",
                encoded({"error": "Command acknowledgement timed out. Refresh to check its state."}),
            )
        self.send(req.reply[0], "application/json", req.reply[1])

    def log_message(self, *args):
        pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--workcell",
        choices=("industrial", "open_tote", "bench"),
        default="industrial",
        help="front-access factory workcell or open bench comparison",
    )
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--team-bind",help="Workstation Tailscale IPv4 address for the shared operator and developer station")
    p.add_argument(
        "--speed", type=float, default=2.0, help="simulated seconds per wall second at target frame rate"
    )
    p.add_argument(
        "--state-dir",
        default=str(Path.home() / ".local" / "state" / "r2r-kitting"),
        help="directory for this console's local history",
    )
    p.add_argument(
        "--no-render",
        action="store_true",
        help="use the live position schematic instead of the MuJoCo camera",
    )
    p.add_argument(
        "--grasp-profile",
        choices=("commissioned", "taught"),
        default="commissioned",
        help="grip loaded before each move",
    )
    p.add_argument(
        "--transport", choices=("supported", "walking"), default="supported", help="loaded aisle carry mode"
    )
    args = p.parse_args()
    if args.workcell == "bench" and args.transport == "walking":
        p.error("Walking-assisted carry requires a factory workcell.")
    if not 0.1 <= args.speed <= 10:
        p.error("--speed must be in [0.1, 10]")
    journal = Journal(args.state_dir)
    server = None
    console = None
    try:
        if args.team_bind:
            import ipaddress
            if ipaddress.ip_address(args.team_bind) not in ipaddress.ip_network('100.64.0.0/10'):
                p.error('--team-bind requires a Tailscale IPv4 address')
        server = StationServer((args.team_bind or "127.0.0.1", args.port), Handler)
        server.team_station=bool(args.team_bind)
        server.history_db=journal.path/"history.sqlite3"
        server.console=None
        server.bench_requested=threading.Event()
        server.bench_ready=threading.Event()
        from sim_kitting.fullstack.operator import WholeBodyConsole
        if args.team_bind:
            from sim_kitting.fullstack.watch import WatchStation, ROOT as PROJECT
            server.watch_feeds=WatchStation(PROJECT/'.operator-runs')
            server.whole_body=WholeBodyConsole(args.state_dir,server.watch_feeds.directory)
        else:
            server.whole_body=WholeBodyConsole(args.state_dir)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"Robot Line Assistant: http://127.0.0.1:{server.server_port}/#operator", flush=True)
        while True:
            start = time.monotonic()
            if server.bench_requested.wait(.035):
                if console is None:
                    console=Console(journal,args.speed,not args.no_render,args.workcell,args.grasp_profile,args.transport)
                    console.tick()
                    server.console=console
                    server.bench_ready.set()
                else:console.tick()
            time.sleep(max(0, 0.035 - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            if hasattr(server, "whole_body"):
                server.whole_body.close()
            server.server_close()
        if console is not None:
            console.close()
        journal.close()


if __name__ == "__main__":
    main()
