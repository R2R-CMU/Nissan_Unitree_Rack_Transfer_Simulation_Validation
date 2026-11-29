"""Score actual opposing surface normals and shelf drag during the lift and withdrawal."""
from collections import Counter
import json
from pathlib import Path
import sys
import mujoco
import numpy as np

folder, output=map(Path,sys.argv[1:])
work=json.loads((folder/'work-order.json').read_text())
serial=work['orders'][0]['serial']
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
p=m.body(serial).id
body=[m.body(i).name for i in m.geom_bodyid];geom=[m.geom(i).name for i in range(m.ngeom)]
with np.load(folder/'trajectory.npz') as source:
    times,states,phases=[source[k] for k in ('time','qpos','phase')]
summary={}
for phase in ('close','lift','extract','inspect_load'):
    indexes=np.flatnonzero(phases==phase)
    if not len(indexes): continue
    counts=Counter();rack_hits=Counter();face_axes=Counter();last_true=None;history=[]
    for i in indexes:
        d.qpos[:]=states[i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        normals={'thumb':[],'other':[]};source=set()
        for c in d.contact:
            if c.dist>.0005:continue
            a,b=map(int,c.geom);normal=c.frame[:3]
            if m.geom_bodyid[a]!=p:a,b=b,a;normal=-normal
            if m.geom_bodyid[a]!=p:continue
            if body[b]=='source_cart':source.add((geom[a][len(serial)+1:],geom[b])); continue
            if not geom[a].endswith('_grasp_face'):continue
            digit = 'thumb' if body[b].startswith('right_hand_thumb') else 'other' if body[b].startswith(('right_hand_index','right_hand_middle')) else None
            if digit is not None:normals[digit].append(d.xmat[p].reshape(3,3).T@normal)
        opposed=bool(normals['thumb'] and normals['other'])
        faces=any(np.dot(a,b)<-.5 for a in normals['thumb'] for b in normals['other'])
        lateral=any(abs(a[1])>.65 and abs(b[1])>.65 and a[1]*b[1]<0 for a in normals['thumb'] for b in normals['other'])
        if source:rack_hits.update(source)
        for key,flag in [('grasp_boss_both',opposed),('opposed_normals_on_boss',faces),('opposing_lateral_faces',lateral),
                         ('source_rack',source),('opposed_while_touching_source',faces and source),
                         ('opposed_while_clear',faces and not source)]:
            if flag:counts[key]+=1
        frame=dict(t=round(float(times[i]),3),source_contacts=sorted([list(q) for q in source]),opposed_surface_normals=faces)
        if faces:
            last_true=frame
            a,b=min(((a,b) for a in normals['thumb'] for b in normals['other']),key=lambda pair:np.dot(*pair))
            def face(n):
                axis=np.argmax(abs(n))
                return 'xyz'[axis]+('+' if n[axis]>0 else '-')
            face_axes[(face(a),face(b))]+=1
        history.append(frame)
    summary[phase]=dict(ticks=len(indexes),counts=counts,last_opposed=last_true,
                        thumb_and_other_contact_normal_axes=[(a,b,n) for (a,b),n in face_axes.most_common()],
                        last_opposed_time_to_phase_end_s=round(float(times[indexes[-1]])-last_true['t'],3) if last_true else None,
                        last_quarter_second_source_contact_ticks=sum(bool(f['source_contacts']) for f in history[-13:]),
                        frequent_source_contacts=[(a,b,n) for (a,b),n in rack_hits.most_common(5)])
output.write_text(json.dumps(dict(run=folder.name,by_phase=summary),indent=2)+'\n')
