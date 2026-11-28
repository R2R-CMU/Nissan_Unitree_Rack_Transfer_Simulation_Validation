import sys, json
from pathlib import Path
from sim_kitting.fullstack import warp_batch, compact_job, sonic
from release_clearance import enable_pillar_clearance
original=compact_job.CompactJob.__init__
def init(self,*args,**kwargs):
    original(self,*args,**kwargs)
    enable_pillar_clearance(self)
compact_job.CompactJob.__init__=init
out=Path(sys.argv[1]);seed=int(sys.argv[2])
warp_batch.run(out,1,seed,"sonic-aisle","cuda:0",True,sonic.HERE/".sonic-models",[(7,7)],True,5,True,"plain","compact","sleep-250hz",True)
p=out/"summary.json";s=json.loads(p.read_text());s["pillar_release_clearance"]=True;p.write_text(json.dumps(s,indent=2)+"\n")
