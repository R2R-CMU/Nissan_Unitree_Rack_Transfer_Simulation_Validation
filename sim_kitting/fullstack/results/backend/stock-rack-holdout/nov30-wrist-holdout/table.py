"""Print the paired table for this protocol from the scored runs (read-only)."""
import json,sys
from pathlib import Path
study=Path(__file__).resolve().parent; plan=json.loads((study/'protocol.json').read_text())
R=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
tot={}
for c in plan['cases']:
    row=[]
    for arm,co in plan['arms'].items():
        f=R/f"{co}-{c['seed']}-{plan.get('profiles',{}).get(arm,plan['profile'])}-s{c['source']:02d}"/'onboard-score.json'
        if not f.exists(): row.append(f'{arm[:4]}: -'); continue
        s=json.loads(f.read_text()); o=s['by_order'][0]
        t=tot.setdefault(arm,dict(n=0,seated=0,unaided=0,drops=0,help=0)); t['n']+=1; t['seated']+=o['accepted']; t['drops']+=o['drop']; t['help']+=o['operator_intervention']; t['unaided']+=bool(o['accepted'] and not o['operator_intervention'])
        row.append(f"{arm[:4]}: seat={int(o['accepted'])} drop={int(o['drop'])} {o['stop'][:38]:38s} {o['cycle_seconds']:7.2f}s err={o.get('position_error_mm',0):7.1f}mm")
    print('S%02d->D%02d b%d %-13s'%(c['source'],o['destination'] if 'o' in dir() else 0,c['block'],o['family'][:13] if 'o' in dir() else ''),' | '.join(row))
print(json.dumps(tot))
