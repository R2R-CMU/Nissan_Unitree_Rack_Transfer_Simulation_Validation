"""Run preregistered, full-source comparisons with a separately qualified fixture."""
import hashlib
import json
import time
from pathlib import Path
from xml.etree import ElementTree as ET
from sim_kitting.fullstack.onboard_campaign import run_in_slot
from sim_kitting.fullstack.onboard_trials import HERE, dump, fingerprints

study = Path(__file__).resolve().parent
root = HERE / "results/onboard"
def read(path):
    return json.loads(path.read_text())

def compare_scene(original, changed, destination):
    control = ET.parse(original / "scene.xml").getroot()
    variant = ET.parse(changed / "scene.xml").getroot()
    root_orig = str(Path.home() / ".local/share/reel-to-real/onboard-frozen-stock-pilot-am")
    root_new = str(Path.home() / ".local/share/reel-to-real/onboard-frozen-no-rails-av")
    cart = control.find(".//body[@name='target_cart']")
    removed = []
    for strip in (0,1):
        name = f"target_cell{destination:02d}_dunnage{strip}"
        item = cart.find(f"geom[@name='{name}']")
        assert item is not None
        removed.append(dict(item.attrib))
        cart.remove(item)
    def canonical(model, directory):
        return ET.canonicalize(ET.tostring(model, encoding="unicode").replace(directory, "$PROJECT"),strip_text=True)
    before,after = canonical(control,root_orig),canonical(variant,root_new)
    assert before == after, "The scene changed beyond the requested two guides"
    return {"removed":removed,"same_remaining_xml_sha256":hashlib.sha256(after.encode()).hexdigest()}

def snapshot(score):
    o = score["by_order"][0]
    phases = [e["phase"] for e in score["provenance"]["vision"]["events"] if "phase" in e]
    unaided = bool(o["accepted"] and not o["operator_intervention"])
    return dict(run=score["run_id"],family=o["family"],destination=o["destination"],source=o["source"],
                seed=score["seed"],unaided=unaided,accepted=o["accepted"],help=o["operator_intervention"],
                drop=o["drop"],stop=score["stop"],sim_seconds=score["sim_seconds"],phases=phases,
                confirmed_in_pocket=o["in_assigned_pocket"],position_error_mm=o["position_error_mm"],
                cycle_if_unaided_s=o["cycle_seconds"] if unaided else None)

def main():
    plan = read(study / "protocol.json")
    certificate = read(HERE / "results/onboard-audit.json")
    hashes = fingerprints()
    assert certificate["passed"] and certificate["source_hashes"]==hashes
    pairs=[]
    for order in plan["orders"]:
        source,seed = order["source"],order["seed"]
        suffix = f"-{seed}-head-rgbd-s{source:02d}"
        old = root / (plan["reference_cohort"]+suffix)
        new = root / (plan["cohort"]+suffix)
        while (root/".station.json").is_file() and read(root/".station.json").get("status") in ("running","queued","rendering"):
            time.sleep(3)
        run_in_slot(new,"head-rgbd",seed,source,plan["cohort"],1)
        a,b = read(old/"onboard-score.json"),read(new/"onboard-score.json")
        assert a["initial_pose"] == b["initial_pose"] and a["profile"]==b["profile"]=="head-rgbd"
        assert a["hardware"]["physics_device"] == b["hardware"]["physics_device"]
        assert set(k for k in hashes if a["provenance"]["code_sha256"][k]!=hashes[k])=={"compact_job.py"}
        assert not b["provenance"]["vision"]["camera_captures"].get("wrist",0) and b["provenance"]["audit_passed"]
        assert b["by_order"][0]["destination"]==order["destination"]
        pairs.append(dict(original=snapshot(a),no_guides=snapshot(b),initial_poses_identical=True,
                          geometry=compare_scene(old,new,order["destination"])))
        dump(study/"pairs.json",dict(terminal=len(pairs),planned=len(plan["orders"]),pairs=pairs))
        print(new.name,b["stop"],b["sim_seconds"],flush=True)
if __name__=="__main__":
    main()
