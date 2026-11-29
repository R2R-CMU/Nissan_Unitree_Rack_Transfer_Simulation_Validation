"""Pair original camera captures and phase-aligned Blender views for the same successful start."""
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/"nov29-head-rgb-min-tags/route-subset"))
from recorded_transfers import add_text, camera_frame, read


def build(root):
    seed=2554518947
    canvas=Image.new("RGB",(1490,886),"#f8f8f4")
    draw=ImageDraw.Draw(canvas)
    add_text(draw,(34,17),"Can the G1 carry the part without the raised markers?",38,True)
    add_text(draw,(35,73),"Identical starting pose, 13 rack tags and one head color camera   /   S08 to D08",22)
    for col,title in enumerate(["Pickup from the G1 head camera","Right hand leaving the source rack","Part after release in D08"]):
        add_text(draw,(34+col*480,121),title,20,True)
    metadata=[]
    for j,(key,label) in enumerate([("stock-route-sparse-bk","Three raised colored markers and four pickup-face dots"),
                                    ("stock-surface-cues-bn","Four pickup-face dots, raised markers removed")]):
        folder=root/f"{key}-{seed}-head-rgb-s08"
        score=read(folder/"onboard-score.json")
        manifest=read(folder/"recordings-final/film-views.json")
        assert score["completed_without_help"]==1 and score["drops"]==0
        assert read(folder/"recordings-final/film-verified.json")["trace_sha256"]==manifest["trajectory_sha256"]==score["provenance"]["trajectory_sha256"]
        with np.load(folder/"trajectory.npz",allow_pickle=False) as tr:
            phase=tr["phase"]
            def midpoint(p):
                times=tr["time"][phase==p]
                return float((times[-1]+times[0])/2)
            reach=midpoint("reach")
            extract=midpoint("extract")+0.5
            final=float(tr["time"][-1])-.7
        photo=min(read(folder/"sensors/exposures.json"),key=lambda s:abs(s["t"]-reach))
        pixels=Image.open(folder/"sensors"/photo["rgb"]).convert("RGB")
        assert sha256(pixels.tobytes()).hexdigest()==photo["rgb_sha256"]
        images=[(pixels,{"camera":"policy-head","source":"sensors/"+photo["rgb"],"original_rgb_sha256":photo["rgb_sha256"],"time_s":photo["t"]}),
                camera_frame(folder,manifest,"grip",extract),camera_frame(folder,manifest,"grip",final)]
        y=166+j*332
        add_text(draw,(35,y),f"{label}   /   Placed in {score['sim_seconds']:.2f} s",23,True,"#20594e")
        for col,(img,provenance) in enumerate(images):
            x=34+col*480
            canvas.paste(img.resize((468,263),Image.Resampling.LANCZOS),(x,y+37))
            caption="Head RGB" if col==0 else "Grip camera"
            add_text(draw,(x,y+302),f"{caption}   {provenance['time_s']:.2f} s",16,color="#4b6062")
            metadata.append({"run":folder.name,"trajectory_sha256":manifest["trajectory_sha256"],**provenance})
    add_text(draw,(35,842),"The left column shows the robot’s sensor input. Observer cameras replay the recorded physics. Both trials use proxy B-pillar parts.",18)
    canvas.save(study/"D08-raised-and-surface.jpg",quality=92,subsampling=0)
    (study/"D08-raised-and-surface.json").write_text(json.dumps(metadata,indent=2)+"\n")


if __name__=="__main__":
    build(Path(sys.argv[1]))
