"""Map each scored destination to its physical shelf row and column."""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyBboxPatch

study=Path(__file__).resolve().parent
pairs=sorted((json.loads(p.read_text()) for p in (study/"pair-scores").glob("*.json")),key=lambda p:p["destination"])
assert [p["destination"] for p in pairs]==list(range(1,16))
fig=plt.figure(figsize=(12.6,5.9),facecolor="white")
fig.text(.048,.925,"Where the rack transfers succeeded",fontsize=25,weight="bold",color="#172a39")
fig.text(.05,.865,"One order per destination. Each pair uses the same robot start and part orientation.",fontsize=12.2,color="#405362")
palette={"Placed":("#cceddf","#144d37"),"Seated¹":("#cce0fb","#164579"),"Dropped":("#f5dad3","#7e2f27"),"Help":("#f2e8cb","#674f16")}
for i,(arm,title) in enumerate([("control","49 fixed signs"),("candidate","13 rack signs")]):
    ax=fig.add_axes([.047+.482*i,.24,.445,.49]); ax.axis("off");ax.set(xlim=(0,5),ylim=(-.05,3.09))
    successes=sum(p[arm]["completed"] for p in pairs)
    ax.set_title(f"{title}   ·   {successes}/15 placed unaided",loc="left",fontsize=14,color="#172a39",pad=9,weight="bold")
    for p in pairs:
        slot=p["destination"];r,c=divmod(slot-1,5);x=c+.03;y=2-r+.045
        s=p[arm]; state="Placed" if s["completed"] else "Seated¹" if s["score"]["accepted"] else "Dropped" if s["drops"] else "Help"
        face,ink=palette[state]
        ax.add_patch(FancyBboxPatch((x,y),.91,.89,boxstyle="round,pad=0.016,rounding_size=0.06",edgecolor="none",facecolor=face))
        ax.text(x+.455,y+.60,f"D{slot:02d}",ha="center",va="center",weight="bold",size=13,color=ink)
        ax.text(x+.455,y+.26,state,ha="center",va="center",size=11,color=ink)
fig.text(.05,.17,"Placed = completed unaided.  Help = the robot stopped without a scored drop.  Dropped = a drop occurred during the order.",fontsize=10.3,color="#31434f")
any_seated=any(p[a]["score"]["accepted"] and not p[a]["completed"] for p in pairs for a in ["control","candidate"])
fig.text(.05,.118,("¹ Seated = physically in the assigned pocket, but the robot requested confirmation.  " if any_seated else "")+"D01–D05 are the top row.",fontsize=10.3,color="#31434f")
fig.text(.05,.057,"MuJoCo Warp simulation  ·  G1 right hand  ·  Head color camera, encoders and IMU  ·  Proxy rack and parts",fontsize=10,color="#4d606c")
fig.savefig(study/"rack-outcomes.png",dpi=165,facecolor="white");plt.close(fig)
