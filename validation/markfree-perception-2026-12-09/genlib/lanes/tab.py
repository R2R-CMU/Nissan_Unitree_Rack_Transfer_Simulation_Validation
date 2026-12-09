import json,glob,os,re,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
rows=collections.defaultdict(list)
for f in sorted(glob.glob(R+'/stock-genlib-*lane-6[0-9][0-9]-head-wrist-rgbd-lane/onboard-score.json')):
    s=json.load(open(f)); m=re.match(r'stock-genlib-(.+)-s(\d+)lane',s['cohort'])
    fail=[o.get('failure') or o.get('reason') for o in s.get('orders',[]) if not o.get('accepted')] if 'orders' in s else []
    rows[(m.group(2),m.group(1))].append((s['seed'],s['accepted'],s['drops'],round(s['sim_seconds'],1),fail))
for k,v in sorted(rows.items()):
    acc=sum(r[1] for r in v); print(f"src{k[0]} {k[1]:8s} accepted {acc}/{len(v)} drops {sum(r[2] for r in v)} sim_s med {sorted(r[3] for r in v)[len(v)//2]}", [(r[0],r[1],r[3]) for r in v])
