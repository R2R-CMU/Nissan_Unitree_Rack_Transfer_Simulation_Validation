import json,glob
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
for f in sorted(glob.glob(S+'lowcmd/*.cmd.json')):
    run=json.load(open(f))['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    kind='lane' if 'bdpilot' in run else 'order'
    SL=json.load(open(S+('lanes/' if kind=='lane' else 'stall/')+run+'.json'))['log']
    for n,o in (sc['by_order'].items() if isinstance(sc['by_order'],dict) else enumerate(sc['by_order'])):
        if o['family']=='back_door_finisher' and o['destination'] in (1,3) and not o['accepted']:
            n=int(n); ph=sorted({e['phase'] for e in SL if e['order']==n})
            print(kind,run[-38:-18],n,o['destination'],'phases logged',ph, {k:o[k] for k in o if k not in('family',)} if kind=='lane' else '')
