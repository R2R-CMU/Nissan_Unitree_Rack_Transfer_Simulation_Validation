"""Compare receiving fixtures after the identical successful pickup and walk."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE, policy_options
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners


def test(archive, condition, original_map, output):
    order = json.loads((archive / "work-order.json").read_text())["orders"][0]
    prefix = f"target_cell{order['target'] + 1:02d}_"
    guide_names = {prefix + "dunnage0", prefix + "dunnage1"}

    class ReceiverJob(OnboardJob):
        def _make_scene(self, *args):
            xml = super()._make_scene(*args)
            if condition != "no-guides":
                return xml
            scene = ET.fromstring(xml)
            cart = scene.find(".//body[@name='target_cart']")
            guides = [g for g in cart.findall("geom") if g.get("name") in guide_names]
            assert len(guides) == 2
            for geom in guides:
                cart.remove(geom)
            return ET.tostring(scene, encoding="unicode")

    expected_top = 1.101 if condition == "lowered" else 1.181
    job = ReceiverJob(orders=[(order["source"], order["target"])], seed=0, sensor_profile="head-rgbd",
                      gait="sonic-aisle", models=HERE / ".sonic-models", **policy_options())
    m, d, p = job.model, job.data, job.policy
    m.opt.timestep = .004
    shelf = m.geom(prefix + "shelf")
    assert abs(float(shelf.pos[2] + shelf.size[2]) - expected_top) < 1e-6
    assert {g for g in guide_names if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, g) >= 0} == (
        set() if condition == "no-guides" else guide_names)
    actual_map = p.tags
    # Replay the original approach in its own surveyed frame. The two fixture
    # alternatives become available to the controller only at the checkpoint.
    p.tags = {int(k): np.asarray(v) for k,v in original_map.items()}
    actual_dest = p.dest.copy()
    if condition == "lowered":
        p.dest[2] += .080
    bus = np.load(archive / "robot-bus.npz")
    trace = np.load(archive / "trajectory.npz")
    cut = int(np.flatnonzero(trace["phase"] == "orient_payload")[0]) - 1
    images = archive / "sensors"
    exposures = {row["t"]:row for row in json.loads((images / "exposures.json").read_text()) if row["camera"] == "head"}
    worst, last = 0., -np.inf
    for i,t in enumerate(bus["time"][:cut + 1]):
        stamp = bus["head"][i]
        frames = {"head": camera_frame(images, exposures[stamp])} if stamp >= 0 else {}
        if frames:
            last = float(t)
        command = p.update(MotorSample(t, *(bus[k][i] for k in ("position","velocity","gyro","acceleration"))), frames)
        for value, key in ((command,"command"),(p.kp,"kp"),(p.kd,"kd")):
            worst = max(worst, float(np.max(np.abs(value-bus[key][i]))))
        assert worst <= 1e-7 and p.phase == trace["phase"][i], (i,p.phase,worst)
    p.tags, p.dest = actual_map, actual_dest
    job.targetq[:], job.kp[:], job.kd[:] = command, p.kp, p.kd
    job.phase, job.last_capture_time = p.phase, last
    job.next_frame = float(bus["time"][cut]) + .004
    for key in ("qpos","qvel","ctrl"):
        getattr(d,key)[:] = trace[key][cut]
    d.time = trace["time"][cut]
    mujoco.mj_forward(m,d)
    assert p.phase == "carry"
    state_hash = sha256(b"".join(trace[k][cut].tobytes() for k in ("qpos","qvel","ctrl"))).hexdigest()
    piece = m.body(order["serial"]).id
    floor = m.geom("floor").id
    names = [m.geom(i).name or "" for i in range(m.ngeom)]
    bodies = [m.body(int(i)).name for i in m.geom_bodyid]
    target, rotation = target_point(m, piece, order["target"], order["family"])
    scorer = mujoco.MjData(m)
    def observe():
        scorer.qpos[:] = d.qpos
        mujoco.mj_kinematics(m,scorer)
        mujoco.mj_comPos(m,scorer)
        mujoco.mj_collision(m,scorer)
        pairs = scorer.contact.geom[:scorer.ncon][scorer.contact.dist[:scorer.ncon]<0]
        other = np.r_[pairs[m.geom_bodyid[pairs[:,0]]==piece,1], pairs[m.geom_bodyid[pairs[:,1]]==piece,0]]
        finger_names = {bodies[k].split("_")[2] for k in other if bodies[k].startswith("right_hand_")}
        yaw = np.degrees(np.arccos(np.clip((np.trace(rotation.T@scorer.xmat[piece].reshape(3,3))-1)/2,-1.,1.)))
        return dict(t=round(float(d.time),3), phase=p.phase,
                    distance_mm=round(float(np.linalg.norm(target-scorer.xpos[piece]))*1000,2), angle_deg=round(float(yaw),2),
                    opposed="thumb" in finger_names and bool({"index","middle"}&finger_names), floor=bool(floor in other),
                    in_contact_with_slot=any(names[k].startswith(prefix) for k in other))
    first = observe()
    assert first["opposed"] and not first["in_contact_with_slot"] and not first["floor"], first
    result = [first]
    engine = factory_engine(job)
    for step in range(3000):
        if step % 20 == 0:
            while live_orders_active():
                time.sleep(.5)
        engine.control_cycle(job)
        job.control_tick()
        result.append(observe())
        if job.final_evaluated:
            break
    job.close()
    report = dict(source=archive.name, condition=condition, shelf_m=expected_top, state_sha256=state_hash,
                  identical_sensor_history_ticks=cut+1, max_command_delta=worst, new_head_frames=job.camera_captures["head"],
                  restored_without_solver_warmstart=True, seconds_budget=60, terminal=bool(job.final_evaluated),
                  status=p.status, final_phase=p.phase, closest_mm=min(s["distance_mm"] for s in result),
                  slot_contact=any(s["in_contact_with_slot"] for s in result), floor_contact=any(s["floor"] for s in result),
                  first=first, last=result[-1], trace=result)
    output.write_text(json.dumps(report, separators=(",",":")) + "\n")
    print(json.dumps({k:v for k,v in report.items() if k!="trace"}),flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("condition", choices=("original","lowered","no-guides","export-survey"))
    parser.add_argument("survey", type=Path)
    parser.add_argument("archive",type=Path,nargs="?")
    parser.add_argument("output",type=Path,nargs="?")
    args = parser.parse_args()
    if args.condition == "export-survey":
        args.survey.write_text(json.dumps({k:v.tolist() for k,v in surveyed_tag_corners().items()}) + "\n")
    else:
        test(args.archive, args.condition, json.loads(args.survey.read_text()), args.output)
