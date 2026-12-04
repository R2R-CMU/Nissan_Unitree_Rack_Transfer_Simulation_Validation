#!/bin/bash
# Reads the registered pilot (PROTOCOL.md) once all 72 runs have scores. Each arm is read with its own source tree.
cd "$(dirname "$0")"; O=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard
V=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/venv/bin/python
sha256sum -c PROTOCOL.sha256 || exit 1
n=$(ls $O/stock-*-ofpilot-*/onboard-score.json 2>/dev/null | wc -l); [ "$n" = 72 ] || { echo "only $n of 72 scored"; exit 1; }
for arm in posture3-gh openfollow-gs; do
PYTHONPATH=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$arm nice $V ../mechanism/lanedisp.py "$O/stock-$arm-ofpilot-*-lane" $arm.json > $arm.txt 2>&1
done
python3 - <<'PY'
import json,statistics as st
a={k:json.load(open(k+'.json')) for k in ('posture3-gh','openfollow-gs')}
def summ(rows):
    r=[x for x in rows if x.get('reached_open')]
    return dict(n=len(rows),placed=sum(bool(x.get('ok')) for x in rows),reached=len(r),med=st.median([x['part_dx'] for x in r]),out20=sum(x['part_dx']<-20 for x in r),hand=st.median([x['hand_dx'] for x in r]),rack=st.median([x['rack_touch'] for x in r]))
c,k=summ(a['posture3-gh']),summ(a['openfollow-gs'])
p1=k['med']>=c['med']+5; p2=k['out20']<=c['out20']; p3=k['placed']>=c['placed']-2
lines=['arm n placed reached-open median-part-depth-change(mm) outward>20 hand-depth-change rack-touch']
for name,s in (('control stock-posture3-gh',c),('candidate stock-openfollow-gs',k)):
    lines.append(f"{name}: {s['n']} {s['placed']} {s['reached']} {s['med']:+.1f} {s['out20']} {s['hand']:+.1f} {100*s['rack']:.0f}%")
lines+= [f"primary (candidate median >= control + 5 mm): {'PASS' if p1 else 'FAIL'}",f"outward>20 not higher: {'PASS' if p2 else 'FAIL'}",f"placed >= control-2: {'PASS' if p3 else 'FAIL'}",f"OVERALL: {'PASSED' if p1 and p2 and p3 else 'NOT PASSED'}"]
open('result.txt','w').write('\n'.join(lines)+'\n'); print('\n'.join(lines))
PY
