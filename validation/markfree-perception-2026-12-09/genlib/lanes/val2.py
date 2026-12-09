import json,os
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
for cell,arms in ((12,('h5-scr','h2-scr','ha')),(11,('p4-scr','ha')),(15,('h5-scr','ha'))):
  for a in arms:
    acc=n=dr=0
    for s in range(701,711):
      f='%s/stock-genlib-%s-s%dlane-%d-head-wrist-rgbd-lane/onboard-score.json'%(R,a,cell,s)
      if os.path.exists(f): sc=json.load(open(f)); acc+=sc['accepted']; dr+=sc['drops']; n+=1
    print(cell,a,acc,'/',n,'drops',dr)
