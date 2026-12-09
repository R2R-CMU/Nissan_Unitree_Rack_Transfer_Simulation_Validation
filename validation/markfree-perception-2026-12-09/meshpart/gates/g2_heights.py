"""G2 (heights): saddle_height and seated_origin_height, box vs mesh copy, and the true lowest hull vertex.
Run with PYTHONPATH=<fork> from the fork root, <fork>/venv/bin/python."""
import json, sys
import numpy as np
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.compact_cell import saddle_height
from sim_kitting.fullstack.onboard_recovery import seated_origin_height
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.physics.industrial_cell import mesh_points, rest_lift, mesh_dir
register_nissan_parts()
FAM = 'lh_upper_b_pillar'
MESH = 'mesh_parts/lh_upper_b_pillar_copy'
out = {}
out['saddle_box_mm'] = 1e3 * saddle_height(FAM)
out['saddle_mesh_mm'] = 1e3 * saddle_height(FAM, MESH)
out['seated_box_mm'] = 1e3 * seated_origin_height(FAM)
out['seated_mesh_mm'] = 1e3 * seated_origin_height(FAM, MESH)
R = placement_rotation(FAM)
pts = mesh_points(MESH)
# True lowest vertex in the seated attitude (the mesh's own vertices, not a box formula)
out['seated_true_lowest_vertex_mm'] = 1e3 * float(-(pts @ R.T)[:, 2].min())
out['rest_lift_box_mm'] = 1e3 * rest_lift(FAM)
out['rest_lift_mesh_mm'] = 1e3 * rest_lift(FAM, MESH)
out['saddle_diff_mm'] = out['saddle_mesh_mm'] - out['saddle_box_mm']
out['seated_diff_mm'] = out['seated_mesh_mm'] - out['seated_box_mm']
out['seated_vertex_diff_mm'] = out['seated_mesh_mm'] - out['seated_true_lowest_vertex_mm']
out['pass_0p5mm'] = all(abs(out[k]) < 0.5 for k in ('saddle_diff_mm', 'seated_diff_mm'))
print(json.dumps(out, indent=1))
