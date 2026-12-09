"""Build MJCF variants of the recorded rack scene with part_08 replaced by convex-hull mesh geoms.

Output: meshspike/xml/<variant>.xml and meshspike/variants.json (metadata, pocket measurements).
  ctrl_box          unmodified scene: box part_08 (20 box/marker geoms, 0.094 kg as recorded)
  pocket_h{N}       trim at POCKET_SCALE, resting in source_cell08 (bottom 2 mm above the shelf), 0.3 kg
  drop_h{N}         same, body raised 20 mm (drop test)
  floor_h{N}        trim at 1.0 scale on the plain floor, away from the rack, 0.3 kg
Part_08 geoms other than the hulls (box geoms and the group-3 datum/inspection markers) are removed.
Hull geoms copy group/contype/conaffinity/friction/condim/solref/solimp/priority from the box part.
Hull masses are proportional to hull volume and sum to MASS.
"""
import json, os
import xml.etree.ElementTree as ET
import numpy as np, mujoco
from scipy.spatial import ConvexHull
from common import SCENE_DIR

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = SCENE_DIR + '/scene.xml'
MASS = 0.3
POCKET_SCALE = 0.77
FLOOR_XY = (1.5, -1.5)
CELL = 'source_cell08'


def measure_pocket(scene_path):
    """Pocket geometry read from the compiled model (not from constants)."""
    m = mujoco.MjModel.from_xml_path(scene_path)
    g = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
    shelf = g(CELL + '_shelf')
    c = m.geom_pos[shelf]; h = m.geom_size[shelf]
    back = m.geom_pos[g(CELL + '_back')]; bh = m.geom_size[g(CELL + '_back')]
    d1 = m.geom_pos[g(CELL + '_divider-1')]; d1h = m.geom_size[g(CELL + '_divider-1')]
    up = g('source_cell03_shelf')  # shelf one level up (cell03 column is directly above cell08)
    upc = m.geom_pos[up]; uph = m.geom_size[up]
    shelf_top = c[2] + h[2]
    ceiling = upc[2] - uph[2]
    x0 = c[0] - h[0]; x1 = c[0] + h[0]
    y_inner = d1[1] - 0.0  # divider-1 sits at the -y wall of cell08
    y_pos_wall = m.geom_pos[g('source_cell09_divider-1')][1]
    y_lo = d1[1] + d1h[1]; y_hi = y_pos_wall - m.geom_size[g('source_cell09_divider-1')][1]
    return dict(shelf_top_m=round(float(shelf_top), 4), ceiling_m=round(float(ceiling), 4),
                height_m=round(float(ceiling - shelf_top), 4),
                x_range_m=[round(float(x0), 4), round(float(x1), 4)], length_m=round(float(x1 - x0), 4),
                y_range_m=[round(float(y_lo), 4), round(float(y_hi), 4)], width_m=round(float(y_hi - y_lo), 4),
                back_wall_inner_x_m=round(float(back[0] - bh[0]), 4), center_xy=[round(float(c[0]), 4), round(float(c[1]), 4)])


def find_body(root, name):
    for b in root.iter('body'):
        if b.get('name') == name:
            return b
    raise KeyError(name)


def build(variant, hull_file, scale, body_xyz, root_template, out_dir):
    root = ET.fromstring(ET.tostring(root_template))
    part = find_body(root, 'part_08')
    box_geoms = part.findall('geom')
    template = box_geoms[0].attrib
    for g in box_geoms:
        part.remove(g)
    hulls = [np.asarray(h, float) for h in json.load(open(hull_file))['pieces']]
    V1 = np.vstack(hulls)
    c = np.array([(V1[:, 0].min() + V1[:, 0].max()) / 2, (V1[:, 1].min() + V1[:, 1].max()) / 2, V1[:, 2].min()])
    verts = [(h - c) * scale for h in hulls]
    vols = np.array([ConvexHull(v).volume for v in verts])
    masses = MASS * vols / vols.sum()
    asset = root.find('asset')
    for i, v in enumerate(verts):
        ms = ET.SubElement(asset, 'mesh')
        ms.set('name', f'part08_hull{i:02d}')
        ms.set('vertex', ' '.join(f'{x:.6f}' for x in v.ravel()))
    for i, mm in enumerate(masses):
        g = ET.SubElement(part, 'geom')
        g.set('name', f'part_08_hull{i:02d}')
        g.set('type', 'mesh')
        g.set('mesh', f'part08_hull{i:02d}')
        g.set('mass', f'{mm:.6f}')
        g.set('pos', '0 0 0')
        g.set('euler', '0 0 0')
        g.set('rgba', '0.79 0.78 0.72 1')
        for k in ('group', 'contype', 'conaffinity', 'friction', 'condim', 'solref', 'solimp', 'priority'):
            g.set(k, template[k])
    part.set('pos', ' '.join(f'{x:.6f}' for x in body_xyz))
    part.set('euler', '0 0 0')
    path = os.path.join(out_dir, f'{variant}.xml')
    ET.ElementTree(root).write(path)
    ext = np.vstack(verts)
    return dict(variant=variant, scale=scale, hulls=len(verts), verts_total=int(sum(len(v) for v in verts)),
                verts_max_per_hull=int(max(len(v) for v in verts)), mass_total_kg=round(float(masses.sum()), 6),
                body_pos_m=[round(float(x), 4) for x in body_xyz],
                extents_m=[round(float(x), 4) for x in (ext.max(0) - ext.min(0))], xml=path)


def main():
    out_dir = os.path.join(HERE, 'xml')
    os.makedirs(out_dir, exist_ok=True)
    root = ET.parse(SCENE).getroot()
    pocket = measure_pocket(SCENE)
    cx, cy = pocket['center_xy']
    meta = dict(pocket=pocket, mesh_1p0_extents_m=[0.4622, 0.1802, 0.0975], variants=[])
    ctrl_path = os.path.join(out_dir, 'ctrl_box.xml')
    ET.ElementTree(root).write(ctrl_path)
    meta['variants'].append(dict(variant='ctrl_box', mass_total_kg=0.094, xml=ctrl_path))
    shelf_top = pocket['shelf_top_m']
    rest_bottom = round(shelf_top + 0.002, 4)
    for n in (8, 16, 32):
        hf = os.path.join(HERE, f'hulls_N{n}.json')
        meta['variants'].append(build(f'pocket_h{n}', hf, POCKET_SCALE, (cx, cy, rest_bottom), root, out_dir))
        meta['variants'].append(build(f'drop_h{n}', hf, POCKET_SCALE, (cx, cy, rest_bottom + 0.02), root, out_dir))
        meta['variants'].append(build(f'floor_h{n}', hf, 1.0, (FLOOR_XY[0], FLOOR_XY[1], 0.002), root, out_dir))
    json.dump(meta, open(os.path.join(HERE, 'variants.json'), 'w'), indent=1)
    print(json.dumps(meta, indent=1))


if __name__ == '__main__':
    main()
