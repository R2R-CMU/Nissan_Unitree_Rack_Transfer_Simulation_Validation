"""Assemble the local operator handoff with only the robot meshes the programs load."""

import argparse
from hashlib import sha256
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

SIM = Path(__file__).resolve().parents[1]
PROJECT = SIM.parent
VENDOR = PROJECT / "robot/groot/vendor/xr_teleoperate"


def source_files():
    seen = {}

    def add(path):
        key = path.relative_to(PROJECT).as_posix()
        seen[key] = path

    for path in sorted(SIM.rglob("*")):
        if not path.is_file() or any(
            k.startswith(".") or k == "__pycache__" for k in path.relative_to(SIM).parts
        ):
            continue
        if (
            path.suffix in (".pyc", ".sqlite3", ".wal", ".tmp")
            or ".partial." in path.name
            or path.name == "MUJOCO_LOG.TXT"
        ):
            continue
        add(path)
    for profile, file in [("g1", "g1_body29_hand14.xml"), ("h1_2", "h1_2.xml")]:
        base = VENDOR / "assets" / profile
        model = base / file
        add(model)
        if (base / "README.md").is_file():
            add(base / "README.md")
        doc = ET.parse(model)
        if profile == "h1_2":
            arm = doc.find(".//body[@name='right_shoulder_pitch_link']")
            wrist = arm.find(".//body[@name='right_wrist_yaw_link']")
            for child in list(wrist):
                if child.tag == "body" or child.get("mesh") == "R_hand_base_link":
                    wrist.remove(child)
            used = {g.get("mesh") for g in arm.iter("geom")}
        else:
            used = {m.get("name") for m in doc.findall("./asset/mesh")}
        for mesh in doc.findall("./asset/mesh"):
            if mesh.get("name") in used:
                add(base / "meshes" / mesh.get("file"))
    # The locomotion test uses extra arm meshes from Unitree's fixed-upper-body
    # gait model. These files are byte-identical between both pinned repositories.
    for mesh in ET.parse(SIM / "locomotion/g1_12dof.xml").findall("./asset/mesh"):
        add(VENDOR / "assets/g1/meshes" / mesh.get("file"))
    add(VENDOR / "LICENSE")
    return seen


def package(dest):
    dest = Path(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    files = source_files()
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        staged = Path(tmp) / "portable.zip"
        with ZipFile(staged, "w", compression=ZIP_DEFLATED, compresslevel=6) as z:
            manifest = {}
            for key, path in sorted(files.items()):
                entry=ZipInfo.from_file(path,"Reel-to-Real/"+key)
                entry.compress_type=ZIP_DEFLATED
                digest=sha256()
                with path.open('rb') as source, z.open(entry,'w') as copy:
                    while block:=source.read(1024*1024):
                        copy.write(block)
                        digest.update(block)
                manifest[key]=digest.hexdigest()
            z.writestr(
                "Reel-to-Real/CONTENTS.sha256",
                "".join(f"{v}  {k}\n" for k, v in manifest.items()),
            )
            z.writestr(
                "Reel-to-Real/START HERE.txt",
                "Open the sim_kitting folder and double-click Open Simulator.command on macOS.\nThe browser runs locally. Work orders require the configured NVIDIA worker. A fresh installation can play the recorded trials offline. On Linux, open it from the terminal.\nOpen the Operator tab to run an order. Developer shows the live pipeline. See sim_kitting/fullstack/README.md for CUDA and tests.\n",
            )
        with ZipFile(staged) as z:
            bad = z.testzip()
            if bad:
                raise RuntimeError("Damaged archive member: " + bad)
        staged.replace(dest)
    print(
        f"{len(files)} files, {dest.stat().st_size / 2**20:.1f} MiB, SHA-256 {sha256(dest.read_bytes()).hexdigest()}"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    package(p.parse_args().output)
