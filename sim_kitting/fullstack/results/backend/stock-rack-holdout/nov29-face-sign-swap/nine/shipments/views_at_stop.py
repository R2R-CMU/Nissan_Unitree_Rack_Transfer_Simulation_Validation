"""Pair the controller's last real exposure with the matching hand-replay frame."""
import hashlib
import json
from pathlib import Path
import subprocess
from io import BytesIO
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageOps

study=Path(__file__).resolve().parent
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
plan=json.loads((study/"protocol.json").read_text())
contact={r["run"]:r for r in json.loads((study/"terminal-load.json").read_text())}
canvas=Image.new("RGB",(1376,926),"#ffffff"); ink=ImageDraw.Draw(canvas)
def font(n,bold=False):
    return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans"+("-Bold" if bold else "")+".ttf",n)
ink.text((32,17),"What the G1 could see when it asked for help",font=font(30,True),fill="#182f3a")
ink.text((32,64),"Head camera supplied to the controller",font=font(22),fill="#314957")
ink.text((700,64),"Right hand viewed from outside the robot",font=font(22),fill="#314957")
for i,seed in enumerate(plan["seeds"]):
    f=runs/f"{plan['candidate']}-{seed}-head-rgb-shipment"
    samples=json.loads((f/"sensors/exposures.json").read_text()); last=samples[-1]
    raw=Image.open(f/"sensors"/last["rgb"]).convert("RGB")
    assert hashlib.sha256(raw.tobytes()).hexdigest()==last["rgb_sha256"]
    clip=f/"recordings-final/film-grip.mp4"
    checked=json.loads((study/(f.name+"-views.json")).read_text())
    assert hashlib.sha256(clip.read_bytes()).hexdigest()==checked["views"]["grip"]["sha256"]
    rendered=json.loads((f/"recordings-final/film-grip.render.json").read_text())
    with np.load(f/"trajectory.npz") as trace: sample_times=trace["time"][rendered["sampled_indices"]]
    frame=int(np.argmin(abs(sample_times-last["t"])))
    assert abs(sample_times[frame]-last["t"])<=0.041
    cmd=["ffmpeg","-hide_banner","-loglevel","error","-threads","2","-i",str(clip),"-vf",f"select=eq(n\\,{frame})","-frames:v","1","-f","image2pipe","-vcodec","png","-threads","1","pipe:1"]
    hand=Image.open(BytesIO(subprocess.check_output(cmd))).convert("RGB")
    y=106+402*i
    for x,im in [(32,raw),(700,hand)]:
        piece=ImageOps.contain(im,(644,340))
        canvas.paste(piece,(x+(644-piece.width)//2,y+(340-piece.height)//2))
    row=contact[f.name]
    label=f"S{row['source']:02d}  ·  {row['family'].replace('_',' ')}  ·  {last['t']:.2f} s  ·  Part motion in the hand over the last 0.30 s: {row['relative_position_span_mm']:.2f} mm"
    ink.text((32,y+349),label,font=font(19),fill="#253e4b")
canvas.save(study/"head-and-hand-at-stop.jpg",quality=92)
