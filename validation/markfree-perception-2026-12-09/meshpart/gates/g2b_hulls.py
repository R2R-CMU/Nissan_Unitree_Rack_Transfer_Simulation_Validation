"""G2b: each hull OBJ vertex set equals the box corners of the same part in the real (radian) box scene.
Usage: python -I g2b_hulls.py <box scene xml> <hull folder> <stock json>"""
import itertools, json, sys
from pathlib import Path
import numpy as np, mujoco
xml, folder, stock = sys.argv[1], Path(sys.argv[2]), json.load(open(sys.argv[3]))
m = mujoco.MjModel.from_xml_string(open(xml).read())
body = m.body('part_02').id
boxes = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body and m.geom_contype[g] == 2]
signs = np.array(list(itertools.product((-1., 1.), repeat=3)))
worst = 0.0
for k, g in enumerate(boxes):
    rot = np.empty(9); mujoco.mju_quat2Mat(rot, m.geom_quat[g]); rot = rot.reshape(3, 3)
    corners = m.geom_pos[g] + (signs * m.geom_size[g]) @ rot.T
    verts = np.array([[float(x) for x in l.split()[1:4]] for l in (folder / f'hull_{k:02d}.obj').read_text().splitlines() if l.startswith('v ')])
    # match each hull vertex to its nearest box corner
    d = np.linalg.norm(verts[:, None] - corners[None], axis=2).min(axis=1).max()
    worst = max(worst, d)
    print(f'hull_{k:02d} {m.geom(g).name} max deviation {d*1e3:.4f} mm')
print('WORST mm', round(worst*1e3, 6), 'PASS' if worst < 1e-6 else 'FAIL')
