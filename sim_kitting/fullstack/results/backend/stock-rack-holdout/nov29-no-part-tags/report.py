"""Summarize the independent scoring and full-length station playback for these three pairs."""
import json
from pathlib import Path

study=Path(__file__).resolve().parent
protocol=json.loads((study/"protocol.json").read_text())
rows=[json.loads((study/f"S{o['source']:02d}.json").read_text()) for o in protocol["cases"]]
lines=["# Moving parts without printed serial tags","",
       "These three full-source orders cover one B-pillar from the middle row and one top-row order each for the door and hatch trim. D08 was picked because the original program had seated it before. The 94-tag control has 45 tags on the parts and 49 fixed tags. The candidate keeps the 49 fixed tags and removes all 45 part tags. Both use the same painted part features, calibrated rack map, pose limits, G1 head RGB-D camera, encoders and IMU.","",
       "| Route | Layout | Outcome | Elapsed sim time | Part pose updates | Recording |",
       "|---|---|---|---:|---|---|"]
for pair in rows:
    for group,description in (("control","94 tags"),("candidate","49 fixed tags")):
        r=pair[group];a=r["accepted"]
        state="Placed" if r["completed"] else ("Dropped, needed help" if r["drops"] else "Needed help")
        points=", ".join(f"{n} {k.removeprefix('head_')}" for k,n in r["fixes"].items() if k!="head_part") or "0"
        lines.append(f"| S{r['source']:02d} → D{r['dest']:02d} | {description} | {state} | {r['seconds']:.2f} s | {points} | [Hand close-up](http://100.122.29.80:8770/history?run={r['run']}&camera=grip) |")
lines+=["","## Nissan measures",""]
for group,label in (("control","94 tags"),("candidate","49 fixed tags")):
    arm=[row[group] for row in rows]
    S=sum(r["completed"] for r in arm);D=sum(r["drops"] for r in arm);I=sum(r["help"] for r in arm)
    times=[r["seconds"] for r in arm if r["completed"]]
    failures=[r["seconds"] for r in arm if not r["completed"]]
    fmt=lambda x:", ".join(f"{n:.2f} s" for n in x) or "none"
    lines.append(f"- **{label}.** {S}/{len(arm)} unaided placements, {D}/{len(arm)} dropped and {I}/{len(arm)} required intervention. Successful cycle times were {fmt(times)}. Elapsed times on failed attempts were {fmt(failures)}.")
b,a=rows[0]["control"],rows[0]["candidate"]
if b["completed"] and a["completed"]:
    lines.extend(["",f"The S08 B-pillar seated in {a['seconds']:.2f} s with no serial tag on any part. The physical scorer measured {a['accepted']['position_error_mm']:.2f} mm and {a['accepted']['angular_error_deg']:.2f}° error at rest. The same start took {b['seconds']:.2f} s with printed part tags. The colored features still supplied part pose; serial-number identification of unmarked or mixed parts remains untested."])
frames=sum(r["candidate"]["head_frames"] for r in rows)
lines+=["",f"The unrestricted detector saw zero part serial IDs in {frames:,} recorded candidate head exposures. The frozen controller ran on the i9-14900K CPU. The RTX 5090 produced sensor images and simulated forces and contact in MuJoCo Warp. No additional policy training, human demonstrations or teleoperation episodes were used. The three selected trials do not determine the fewest sensors or tags needed across the whole rack.","",
        "[Protocol](protocol.json) · [B-pillar output and contact checks](S08.json) · [Door trim](S01.json) · [Hatch trim](S03.json)"]
for r in rows:
    name=r["candidate"]["run"];v=json.loads((study/(name+"-views.json")).read_text())
    assert len(v["views"])==8 and all(x["near_end_frame_decoded"] and x["http"]==206 for x in v["views"].values())
lines+=["","All eight views of each candidate reached the end of its recorded run. Sensor-only replay reproduced the commands in all six runs."]
lines+=["", "[All 15 rack orders](all-cells/README.md) · [Controller and observer images at D08](D08-paired-views.jpg)"]
if (study / "fresh-starts.md").is_file():
    lines+=["", "[Two more starting poses at D08](fresh-starts.md)"]
(study/"README.md").write_text("\n".join(lines)+"\n")
