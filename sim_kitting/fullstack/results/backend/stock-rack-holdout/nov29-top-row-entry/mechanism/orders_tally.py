"""Per-order and per-arm summary of a registered continuous-orders study, straight from the scores."""
import json,os,sys
import numpy as np
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'+sys.argv[1]+'/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(H+'protocol.json')); summary={}
for arm,co in p['arms'].items():
    tot=dict(orders=0,reached_last=0,left_or_fell=0,attempted=0,unaided=0,seated_help=0,drops=0,help=0,sim=0.); rows=[]
    for c in p['cases']:
        f=R+f"{co}-{c['seed']}-{p['profiles'][arm]}-shipment"
        if not os.path.exists(f+'/onboard-score.json'):
            if os.path.exists(f+'/progress.json'): rows.append('   order %d running %s'%(c['order'],json.load(open(f+'/progress.json')).get('sim_seconds')))
            continue
        s=json.load(open(f+'/onboard-score.json')); q=np.load(f+'/trajectory.npz',allow_pickle=True)['qpos']; e=q[-1,:3]
        att=[o for o in s['by_order'] if o['attempted']]; helped=sum(o['robot_requested_help'] for o in att); sh=sum(o['accepted'] and o['robot_requested_help'] for o in att)
        fell=e[2]<.6; away=bool(e[0]<-1.6 or e[0]>1.2 or e[1]<-1.6 or e[1]>3.2)
        end='reached the last part' if s['attempted']==15 else 'robot fell' if fell else 'robot left the cell' if away else 'signs lost inside the cell' if 'localization' in s['stop'] else s['stop'][:40]
        tot['orders']+=1; tot['reached_last']+=s['attempted']==15; tot['left_or_fell']+=bool(fell or away); tot['attempted']+=s['attempted']; tot['unaided']+=s['completed_without_help']; tot['seated_help']+=sh; tot['drops']+=s['drops']; tot['help']+=helped; tot['sim']+=s['sim_seconds']
        rows.append('   order %d: attempted %2d unaided %2d seated+help %d drops %d help %2d | %s | %.0f s | %s'%(c['order'],s['attempted'],s['completed_without_help'],sh,s['drops'],helped,end,s['sim_seconds'],' '.join(('S' if o['accepted'] else 'x')+('?' if o['robot_requested_help'] else '')+('d' if o['drop'] else '') for o in att)))
    summary[arm]=tot; print('==',arm,co,tot); print('\n'.join(rows))
json.dump(summary,open(H+'arms-summary.json','w'),indent=2)
