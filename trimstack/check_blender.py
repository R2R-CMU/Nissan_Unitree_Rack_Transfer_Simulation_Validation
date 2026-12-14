"""Run with the Blender interpreter. Validate exact replay at three discrete frames."""
from pathlib import Path
import json,sys
import bpy, numpy as np, mujoco as mj
f=Path(sys.argv[-1])
bpy.ops.wm.open_mainfile(filepath=str(f/'replay.blend'))
m=mj.MjModel.from_xml_path(str(f/'blender.xml'))
d=mj.MjData(m)
scene=bpy.context.scene
q=np.load(f/'trajectory.npz')['qpos']
errors=[]
assert len(q)==scene.frame_end
for i in sorted({0,len(q)//2,len(q)-1}):
    scene.frame_set(i+1)
    d.qpos[:]=q[i]
    mj.mj_forward(m,d)
    bpy.context.view_layer.update()
    objects=[o for o in scene.objects if 'mj_geom_id' in o]
    err=max(float(np.linalg.norm(np.array(o.matrix_world.translation)-d.geom_xpos[o['mj_geom_id']])) for o in objects)
    errors.append(dict(frame=i+1,geometry=len(objects),max_error_m=err))
    assert err<.00001,err
(f/'blender_audit.json').write_text(json.dumps(errors,indent=2))
scene.camera=bpy.data.objects['source']
scene.render.filepath=str(f/'blender.png')
scene.render.resolution_percentage=75
bpy.ops.render.render(write_still=True)

