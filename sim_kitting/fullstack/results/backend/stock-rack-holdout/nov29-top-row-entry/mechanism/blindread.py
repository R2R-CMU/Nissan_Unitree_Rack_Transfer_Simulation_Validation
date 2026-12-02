import json,glob,os,collections,sys
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def allev(j,acc):
    if isinstance(j,dict):
        for v in j.values(): allev(v,acc)
    elif isinstance(j,list):
        for e in j:
            if isinstance(e,dict) and 'event' in e: acc.append(e)
            else: allev(e,acc)
for co in sys.argv[1:]:
    c=collections.Counter(); tot=collections.Counter()
    for f in sorted(glob.glob(R+f'stock-{co}-pilot-*-shipment')):
        if not os.path.exists(f+'/onboard-score.json'):
            if os.path.exists(f+'/progress.json'): p=json.load(open(f+'/progress.json')); print('  running %s s, %s'%(p.get('sim_seconds'),p.get('phase')))
            continue
        sc=json.load(open(f+'/onboard-score.json')); ev=[]; allev(sc,ev)
        tot['orders']+=1; tot['attempted']+=sc['attempted']; tot['unaided']+=sc['completed_without_help']; tot['seated']+=sc['accepted']; tot['drops']+=sc['drops']; tot['tilt or lost']+=('imu_tilt' in sc['stop'] or 'localization_lost' in sc['stop'])
        print(' ',co,'attempted',sc['attempted'],'unaided',sc['completed_without_help'],'seated',sc['accepted'],'drops',sc['drops'],sc['stop'][:38],'|',' '.join(('S' if o['accepted'] else 'x')+('?' if o['robot_requested_help'] else '')+('d' if o['drop'] else '') for o in sc['by_order'] if o['attempted']))
        for e in ev:
            if e['event']=='placing_after_giving_up':
                o=sc['by_order'][e['order']]; k='seated' if o['accepted'] else 'dropped' if o['drop'] else 'in pocket, not seated' if o['in_assigned_pocket'] else 'elsewhere, not dropped'; c[(e['reason'][:24],k)]+=1
                assert not (o['accepted'] and not o['robot_requested_help']), 'COUNTED UNAIDED'
    print(co,dict(tot),'| after giving up:',dict(c))
