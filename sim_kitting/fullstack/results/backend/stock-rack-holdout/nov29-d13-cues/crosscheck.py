"""Apply the D13-derived motor-effort observation to all archived matches, without rerunning a policy."""
from pathlib import Path
import json
import numpy as np
import mujoco
from compare import episodes
from hashlib import sha256
read=lambda p:json.loads(p.read_text())
here=Path(__file__).resolve().parent
cohort=here.parent/'nov29-all-cell-tag-comparison'
pairs=read(cohort/'results.json')['pairs'];root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
out=[]
for p in pairs:
    for layout in ('baseline','reduced'):
        r=p[layout];folder=root/r['run'];path=folder/'robot-bus.npz'
        with np.load(path) as f:b={k:f[k] for k in ('time','phase','position','velocity','command','kp','kd')}
        m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
        thumb=[j for j in range(m.nu) if m.actuator(j).name.startswith('right_hand_thumb')]
        fingers=[j for j in range(m.nu) if m.actuator(j).name.startswith(('right_hand_index','right_hand_middle'))]
        t=b['time'];i=np.maximum(np.arange(len(t))-1,0)
        effort=b['kp'][i]*(b['command'][i]-b['position'])-b['kd'][i]*b['velocity']
        gate=(np.linalg.norm(effort[:,thumb],axis=1)<.12)&(np.linalg.norm(effort[:,fingers],axis=1)<.20)
        events=[]
        for phase in ('insert','lower'):
            for a,z in episodes(t,gate & (b['phase']==phase)):
                if z-a<.25:continue
                first=t[(t>=a+.25)&(t<=z+.001)]
                if len(first):events.append(dict(phase=phase,first_eligible_s=round(float(first[0]),3),low_interval_s=[a,z]))
        out.append(dict(run=r['run'],layout=layout,source=p['source'],destination=p['destination'],physical_drop=r['drop'],success=r['success'],help=r['help'],drop_evidence=r['drop_timing'],entered_insert=bool((b['phase']=='insert').any()),first_candidate=min(events,key=lambda v:v['first_eligible_s']) if events else None,bus_sha256=sha256(path.read_bytes()).hexdigest()))
(here/'all-30-effort.json').write_text(json.dumps(out,indent=2)+'\n')
