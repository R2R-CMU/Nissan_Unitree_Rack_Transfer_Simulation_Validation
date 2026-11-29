"""Compare simultaneous native head frames at the original eight-tag carry failure."""
from hashlib import sha256
import json
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from trial import run_folder,spec,study

def font(size,heavy=False):
    return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans"+("-Bold" if heavy else "")+".ttf",size)
def read(p):
    return json.loads(p.read_text())
def sheet():
    seed=spec["seeds"][0]
    labels={"reference":"13 originally installed signs","control":"Original eight signs","candidate":"Revised eight signs"}
    det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    out=Image.new("RGB",(1296,662),"#f7f8f5")
    draw=ImageDraw.Draw(out)
    draw.text((17,10),"What the head camera saw during the carry",font=font(26,True),fill="#1a292a")
    manifest=[]
    for col,arm in enumerate(labels):
        f=run_folder(spec[arm],seed); base=f/"sensors"; captures=read(base/"exposures.json")
        draw.text((15+col*430,54),labels[arm],font=font(20,True),fill="#1a292a")
        for row,ts in enumerate([19.82,20.38]):
            rec=min(captures,key=lambda x:abs(x["t"]-ts))
            if abs(rec["t"]-ts)>.25:
                draw.text((16+col*430,90+270*row),"Controller had already stopped",font=font(17),fill="#384a49")
                manifest.append(dict(arm=arm,t_requested=ts,frame=None));continue
            orig=Image.open(base/rec["rgb"]).convert("RGB")
            assert sha256(orig.tobytes()).hexdigest()==rec["rgb_sha256"]
            corners,ids,_=det.detectMarkers(cv2.cvtColor(np.asarray(orig),cv2.COLOR_RGB2GRAY))
            seen=[] if ids is None else sorted(map(int,ids.flatten()))
            marks=[]
            if ids is not None:
                overlay=ImageDraw.Draw(orig)
                for pts,i in zip(corners,ids.flatten()):
                    if int(i) not in (198,344):continue
                    coords=[tuple(map(float,p)) for p in pts.reshape(-1,2)]
                    overlay.line(coords+[coords[0]],fill="#00efff" if i==344 else "#ffbf4a",width=3)
                    marks.append(int(i))
            orig=orig.resize((418,235),Image.Resampling.LANCZOS)
            x=15+col*430;y=86+row*269;out.paste(orig,(x,y))
            signs=", ".join(map(str,seen)) or "none"
            draw.text((x,y+238),f'{rec["t"]:.2f} s    Signs in frame: {signs}',font=font(15),fill="#233533")
            manifest.append(dict(arm=arm,run=f.name,t_requested=ts,t=rec["t"],rgb_sha256=rec["rgb_sha256"],frame=rec["rgb"],seen=seen,outlined=marks))
    draw.text((16,634),"Actual head-camera exposures. Cyan outlines the added sign, 344. Each robot followed its own path.",font=font(17),fill="#334946")
    out.save(study/"carry-head-views.jpg",quality=92)
    (study/"carry-head-views.json").write_text(json.dumps(manifest,indent=2)+"\n")

if __name__=="__main__":sheet()
