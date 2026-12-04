"""Scorer-side: does a part that failed to seat earlier in the same order, lying in a NEIGHBOURING destination
pocket, lower the chance that the next part seats? Registered fi orders (16)."""
import json,collections
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
T=collections.defaultdict(lambda:[0,0,0]); P=collections.defaultdict(lambda:[0,0,0]); prior=collections.defaultdict(lambda:[0,0])
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']:
        sc=json.load(open(R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment/onboard-score.json")); state={}; fails=0
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            d=o['destination']; fam=o['family'][:4]; row=(d-1)//5
            nb=[x for x in (d-1,d+1) if (x-1)//5==row and x in state]
            bad=sum(state[x]=='unseated-in-rack' for x in nb); good=sum(state[x]=='seated' for x in nb)
            key=(fam,'neighbour holds an unseated part' if bad else ('neighbours seated only' if good else 'no neighbour placed yet'))
            T[key][0]+=1; T[key][1]+=o['accepted']; T[key][2]+=o['drop']
            k2=(fam,min(fails,3)); P[k2][0]+=1; P[k2][1]+=o['accepted']; P[k2][2]+=o['drop']
            if o['accepted']: state[d]='seated'
            elif o['physically_released'] and o['in_assigned_pocket']: state[d]='unseated-in-rack'
            elif o['physically_released'] and not o['drop']: state[d]='unseated-in-rack'
            else: state[d]='elsewhere'
            fails+=not o['accepted']
for k in sorted(T): print('%s | %-34s n=%3d seated %3d (%2.0f%%) drops %2d'%(k[0],k[1],T[k][0],T[k][1],100*T[k][1]/T[k][0],T[k][2]))
print('--- by number of earlier failed parts in the same order (any pocket)')
for k in sorted(P): print('%s | earlier failures %s n=%3d seated %3d (%2.0f%%) drops %2d'%(k[0],'3+' if k[1]==3 else k[1],P[k][0],P[k][1],100*P[k][1]/P[k][0],P[k][2]))
