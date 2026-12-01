"""Replay a run from its recorded sensors and print the controller's own event log tail (diagnostic)."""
import sys,json
from pathlib import Path
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery
keep=[]
init=onboard_recovery.InspectionPolicy.__init__
def patched(self,*a,**k):
    init(self,*a,**k); keep.append(self)
onboard_recovery.InspectionPolicy.__init__=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(Path(sys.argv[1]))
except Exception as e: print('replay error',e)
p=keep[0]; t0=float(sys.argv[2]) if len(sys.argv)>2 else 0
for e in p.events:
    if e.get('t',0)>=t0: print('EV',json.dumps(e)[:230])
print('EV nav: valid',p.nav.valid,'last_fix',round(p.nav.last_fix,2),'path_since_fix',round(p.path_since_fix,2),'clock',round(p.clock,2),'fixes',p.nav.fixes)
