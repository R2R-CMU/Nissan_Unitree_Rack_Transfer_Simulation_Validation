import json,os,collections,math
import numpy as np
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=[]
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']: runs.append((st,R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment"))
def wilson(k,n,z=1.96):
    if n==0: return (float('nan'),)*2
    ph=k/n; d=1+z*z/n; c=ph+z*z/(2*n); h=z*math.sqrt(ph*(1-ph)/n+z*z/(4*n*n)); return ((c-h)/d,(c+h)/d)
tot=collections.Counter(); fam=collections.defaultdict(collections.Counter); cyc=[]; orders=[]; wall=[]
for st,f in runs:
    sc=json.load(open(f+'/onboard-score.json')); s=json.load(open(f+'/summary.json')) if os.path.exists(f+'/summary.json') else {}
    orders.append((st,sc['attempted'],sc['completed_without_help'],sc['accepted'],sc['drops'],sc['sim_seconds'],sc['stop'][:40]))
    for k in ('wall_seconds','wall_clock_seconds','elapsed_wall_s'):
        if k in sc: wall.append(sc[k])
        elif k in s: wall.append(s[k])
    for o in sc['by_order']:
        tot['parts']+=1
        if not o['attempted']: tot['unattempted']+=1; continue
        k=o['family'][:9]; u=o['accepted'] and not o['robot_requested_help']
        for d in (tot,fam[k]):
            d['attempted']+=1; d['unaided']+=bool(u); d['seated']+=bool(o['accepted']); d['seated_help']+=bool(o['accepted'] and o['robot_requested_help']); d['drop']+=bool(o['drop']); d['help']+=bool(o['robot_requested_help'])
        if u: cyc.append(o['cycle_seconds'])
sim=sum(o[5] for o in orders); a=tot['attempted']
print('orders',len(orders),'parts ordered',tot['parts'],'attempted',a,'unattempted',tot['unattempted'])
for name,k in (('unaided','unaided'),('drops','drop'),('help requests','help'),('seated but help requested','seated_help')):
    lo,hi=wilson(tot[k],a); print('%-28s %3d of %d attempted = %.1f%% (95%% interval %.0f-%.0f%%) | of 240 ordered: %.1f%%'%(name,tot[k],a,100*tot[k]/a,100*lo,100*hi,100*tot[k]/240))
for k,d in fam.items(): print('  ',k,'attempted',d['attempted'],'unaided',d['unaided'],'seated',d['seated'],'drops',d['drop'],'help',d['help'])
cyc=np.array(cyc); print('unaided cycle s: n=%d median %.1f, range %.1f-%.1f, 90th pct %.1f'%(len(cyc),np.median(cyc),cyc.min(),cyc.max(),np.percentile(cyc,90)))
print('simulated time total %.0f s; unaided parts per simulated hour %.1f; order duration median %.0f s (range %.0f-%.0f)'%(sim,3600*tot['unaided']/sim,np.median([o[5] for o in orders]),min(o[5] for o in orders),max(o[5] for o in orders)))
print('orders that attempted all 15:',sum(o[1]==15 for o in orders),'| orders with all 15 unaided:',sum(o[2]==15 for o in orders),'| unaided per order:',sorted(o[2] for o in orders))
print('endings',collections.Counter(o[6] for o in orders).most_common()); print('wall fields found',len(wall))
import glob
f=runs[0][1]; print(sorted(os.listdir(f))); sc=json.load(open(f+'/onboard-score.json')); print([k for k in sc.keys()][:40])
