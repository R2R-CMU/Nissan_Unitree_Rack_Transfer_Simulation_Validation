"""Per-phase time budget, adopted controller, 16 registered orders (runs listed in gh-where.json): simulated seconds
spent in each controller phase, total and per order; split by whether the part (order_index) ended placed unaided."""
import json,numpy as np,collections,statistics as st
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
d=json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json'))
ok={(r['run'],r['n']):bool(r['accepted'] and not r['help']) for r in d}
tot=collections.Counter(); bypart={True:collections.Counter(),False:collections.Counter()}; npart={True:0,False:0}; durs=[]
for run in sorted({r['run'] for r in d}):
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']
    dt=np.diff(tm,append=tm[-1]); durs.append(tm[-1]-tm[0])
    for p in set(ph): tot[p]+=dt[ph==p].sum()
    for n in set(oi.tolist()):
        k=ok.get((run,int(n)))
        if k is None: continue
        npart[k]+=1; s=oi==n
        for p in set(ph[s]): bypart[k][p]+=dt[s&(ph==p)].sum()
N=len(durs); T=sum(durs)
print('orders %d; simulated duration per order median %.0f s (range %.0f-%.0f); %.1f s per unaided placement'%(N,st.median(durs),min(durs),max(durs),T/sum(ok.values())))
print('%-22s %8s %6s %10s %10s'%('phase','s/order','share','s/placed','s/lost'))
for p,v in tot.most_common():
    print('%-22s %8.1f %5.1f%% %10.1f %10.1f'%(p,v/N,100*v/T,bypart[True][p]/max(npart[True],1),bypart[False][p]/max(npart[False],1)))
