"""Recount (2026-12-05): a6.py, guard.py and confirm.py counted a placement as unaided with
`accepted and not o.get('help')`; score files have no `help` key (assistance is `robot_requested_help` /
`operator_intervention`), so assisted placements were counted as unaided. This recounts every affected group."""
import json,glob
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
UN=lambda o: bool(o['accepted'] and not o.get('robot_requested_help') and not o.get('operator_intervention'))
for study,arms,groups in (('a6',('posture3-gh','pathleg-gr'),('s11','s1','s12','s8','s4','s15')),('guard',('posture3-gh','uniformleg-gq'),('s1','s5','s8','s12','s15')),
                          ('s11lane',('posture3-gh','uniformleg-gq'),('',))):
    for g in groups:
        row=[]
        for a in arms:
            fs=glob.glob(R+f'stock-{a}-{study}-{g}-*-lane/onboard-score.json') if g else glob.glob(R+f'stock-{a}-{study}-*-lane/onboard-score.json')
            os_=[json.load(open(f))['by_order'][0] for f in fs]
            row.append('%s accepted %d unaided %d (n=%d)'%(a,sum(bool(o['accepted']) for o in os_),sum(UN(o) for o in os_),len(os_)))
        print(study,g or 'all',' | '.join(row))
