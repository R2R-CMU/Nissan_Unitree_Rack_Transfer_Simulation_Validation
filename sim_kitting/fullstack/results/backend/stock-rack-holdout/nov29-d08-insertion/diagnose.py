"""Join exact sensor-only replay with a separate offline physical audit of the divider."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np
from sim_kitting.fullstack.compact_cell import cell, local
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay

def clean(v):
    return np.asarray(v).round(4).tolist()

def measure(folder):
    history = {}
    events = []
    original = OnboardPolicy.update

    def sample(self, packet, frames):
        phase = self.phase
        before = len(self.events)
        out = original(self, packet, frames)
        events.extend(item for item in self.events[before:] if item.get("event") in ("hold_forward_to_center_part","clear_to_advance"))
        if phase not in ('preinsert', 'insert', 'lower','open') or self.pose_anchor is None:
            return out
        wrist = self.data.site('grasp_center')
        estimated_part = wrist.xpos + wrist.xmat.reshape(3,3) @ self.pose_anchor[0]
        finger = self.data.body('right_hand_middle_1_link')
        history[round(float(packet.time),3)] = {
            'phase':phase,'command':clean(self.target_hand), 'wrist':clean(local('target',wrist.xpos)),
            'part':clean(local('target',estimated_part)), 'middle':clean(local('target',finger.xpos)),
            'base':clean(self.pose_estimate), 'seat':clean(self.dest), 'planned_wrist':clean(self.place),
            'image_age_s':round(float(self.clock-self.last_loaded_image),3),
            'fix_age_s':round(float(self.clock-self.nav.last_fix),3)}
        return out

    with patch.object(OnboardPolicy,'update',sample):
        rp=replay(folder)
    assert rp['passed'] and rp['max_command_delta']==0
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    d=mujoco.MjData(m)
    wall=m.geom('target_cell08_divider-1')
    gnames=[m.geom(i).name for i in range(m.ngeom)]
    bnames=[m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
    captures=[]
    with np.load(folder/'trajectory.npz') as f:
        ts=f['time']; qpos=f['qpos']
        for i in range(0,len(ts),5):
            t=round(float(ts[i]),3)
            if t not in history:continue
            d.qpos[:]=qpos[i];mujoco.mj_forward(m,d)
            touch=set()
            for c in d.contact:
                if c.dist>.0005 or wall.id not in c.geom:continue
                k,=set(map(int,c.geom))-{wall.id}
                touch.add(bnames[k])
            s=history[t]
            captures.append(dict(t=t,sensor=s,actual={name:clean(local('target',v)) for name,v in {
                'wrist':d.site('grasp_center').xpos,'part':d.body('part_08').xpos,
                'middle':d.body('right_hand_middle_1_link').xpos, 'pelvis':d.body('pelvis').xpos}.items()},
                divider_contact=sorted(touch)))
    if not captures:
        mujoco.mj_forward(m,d)
    center=cell('target',7)
    return {'run':folder.name,'sensor_replay':rp,'units':'metres in destination rack frame: +x into shelf, +y from divider-1 toward cell center, +z up. Physical and estimated pose samples at 10Hz; contact tolerance 0.5mm.',
            'shelf_reference':clean(center),'divider_center':clean(local('target',d.geom_xpos[wall.id])),
            'divider_half_size':clean(wall.size),'samples':captures,'clearance_events':events}
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);parser.add_argument('out',type=Path);a=parser.parse_args()
    data=measure(a.folder);a.out.write_text(json.dumps(data,separators=(',',':'))+'\n')
    x=data['samples']
    print(data['run'],len(x),data['divider_center'],data['divider_half_size'])
    for v in ([x[0],next((r for r in x if r['divider_contact']),x[-1]),x[-1]] if x else []):
        print(v)
