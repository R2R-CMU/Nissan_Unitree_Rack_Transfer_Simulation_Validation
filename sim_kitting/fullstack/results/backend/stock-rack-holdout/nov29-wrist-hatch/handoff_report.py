from pathlib import Path
import json
import math
p=Path(__file__).parent;read=lambda f:json.loads(f.read_text());s=read(p/'handoff-diagnostic.json');f=read(p/(s['run']+'-films.json'));r=read(p/'retained-trace-carry-limiter.json');step=max(r['rows'],key=lambda x:abs(x['original_wrist_roll_step_rad']));assert f['range_status']==206 and len(f['source'])==2 and len(f['observer']['sha256'])==7
trial=s['scores'][0];times=s['contacts']['intervals'];base='http://100.122.29.80:8770/history?run='+s['run']+'&camera='
text=f'''# What happened at the handoff to carrying?

On the earlier S03 wrist-guided trial, the controller requested a {math.degrees(abs(step['original_wrist_roll_step_rad'])):.1f}° wrist roll change in one 20 ms update. Within 40 ms the G1 lost its opposing finger contact. We tested one transfer with a right-arm command limiter during load inspection and carry. Both runs used the same two cameras, mounted robot, 94-tag fixture and identical seed.

On the recorded inputs from the run that reached carry, the limit reduced the wrist roll command step at {step['t']:.2f} s to {math.degrees(abs(step['limited_wrist_roll_step_rad'])):.2f}°. The limit changed an arm command first at {r['first']['time_s']:.2f} s in `{r['first']['logged_phase']}`. This is a comparison on the same sensor data. It measures a change in command, without demonstrating what would happen to the part.

In the separate full-physics run, the source grasp failed before the carry transition. Opposing finger contact ended at {times['opposed_fingers'][-1][1]:.2f} s and all hand contact at {times['right_hand'][-1][1]:.2f} s. The highest lift was {1000*trial['lift_m']:.1f} mm. The G1 subsequently stopped at {s['simulation_seconds']:.3f} s when its cameras failed to confirm the load. The scorer counted one dropped part and one intervention. No successful cycle time is available. The run used zero training episodes, CPU control and the RTX 5090 for simulation. Both real sensor streams and seven observer views cover the full trial. [Wrist sensor]({base}policy-wrist) · [Head sensor]({base}policy-head) · [Opposing fingers]({base}grip)

The motor step warrants fixing, but the effect on physical retention at this transition remains unverified. [Ground-truth contact scoring and sensor-only replay](handoff-diagnostic.json) · [Fixed-trace command comparison](retained-trace-carry-limiter.json) · [Test protocol](handoff-protocol.json)
'''
(p/'handoff.md').write_text(text)
