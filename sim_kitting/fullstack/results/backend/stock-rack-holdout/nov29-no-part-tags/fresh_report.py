"""Summarize the two new starts separately from the earlier selected transfer."""
import json
from pathlib import Path
root = Path(__file__).resolve().parent
get=lambda path:json.loads(path.read_text())
plan=get(root/"fresh-protocol.json")
pairs=[get(root/f"fresh-{i+1}.json") for i in range(len(plan["cases"]))]
lines=["# Two new B-pillar starts at D08","",
       "The G1 ran each of two new starting poses with and without the 45 serial tags on the parts. The racks, 49 stationary AprilTags, painted features, G1 head camera, encoders and IMU were identical. The order of the two conditions was reversed on the second start. D08 was chosen after its earlier success.","",
       "| Start | Tags on parts | Result | Sim time | Recording |","|---|---:|---|---:|---|"]
for order,pair in zip(plan["cases"],pairs):
    assert order["seed"] == pair["seed"]
    for key,num in (("control",45),("candidate",0)):
        r=pair[key]
        views=get(root/(r["run"]+"-views.json"))["views"]
        assert len(views)==8 and all(v["near_end_frame_decoded"] and v["http"]==206 for v in views.values())
        outcome="Seated unaided" if r["completed"] else ("Dropped, needed help" if r["drops"] else "Needed help")
        lines.append(f"| {pair['seed']} | {num} | {outcome} | {r['seconds']:.2f} s | [Right hand](http://100.122.29.80:8770/history?run={r['run']}&camera=grip) |")
lines+=["","## Nissan measures",""]
for key,caption in [("control","With part tags"),("candidate","Without part tags")]:
    rows=[v[key] for v in pairs]
    passed=sum(r["completed"] for r in rows)
    successes=", ".join(f"{r['seconds']:.2f} s" for r in rows if r["completed"]) or "none"
    failures=", ".join(f"{r['seconds']:.2f} s" for r in rows if not r["completed"]) or "none"
    lines.append(f"- **{caption}.** {passed}/2 unaided, {sum(r['drops'] for r in rows)}/2 dropped and {sum(r['help'] for r in rows)}/2 needed help. Successful cycle times: {successes}. Elapsed time on failed attempts: {failures}.")
lines+=["","No new training episodes, human videos or teleoperation demonstrations. The CPU ran control and perception; the RTX 5090 produced physics and camera images. Two fresh starts in one cell give limited evidence about variation at D08. All four trials and 32 views are retained.",
        "","[Seed rule and protocol](fresh-protocol.json) · [First paired trial](fresh-1.json) · [Second paired trial](fresh-2.json) · [Earlier three-family comparison](README.md)"]
(root/"fresh-starts.md").write_text("\n".join(lines)+"\n")
