"""World pieces for the generator, read from the recorded scene (read-only): the rack, the other parts (static), and
the active part's collidable box geoms. Mesh geoms (the robot, the hall's meshes) and materials are dropped; the part's
marker geoms (datum / inspection / mark / boss_dot ...) are dropped, as in posebench/build_real.py."""
import copy, xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as Rot

SCENE = ('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
         'stock-posture3-gh-1373938591-head-wrist-rgbd-shipment/scene.xml')
MARK = ('dot', 'mark', 'metro', 'label', 'datum', 'inspection')
# source slot family, by part number (work-order.json: part_NN sits in cell NN; period 3)
FAMILY = {**{k: 'back_door' for k in (1, 4, 7, 10, 13)}, **{k: 'pillar' for k in (2, 5, 8, 11, 14)},
          **{k: 'hatch' for k in (3, 6, 9, 12, 15)}}
SEAT = {'back_door': 'part_01', 'pillar': 'part_02', 'hatch': 'part_03'}   # top-row seats used for the benchmark

_ROOT = None
def root():
    global _ROOT
    if _ROOT is None:
        _ROOT = ET.parse(SCENE).getroot()
    return _ROOT

def _prune(el, pred):
    for c in list(el):
        if c.tag == 'geom' and pred(c):
            el.remove(c)
        elif c.tag in ('joint', 'freejoint') and el.tag == 'body' and not el.get('name', '').startswith('part_'):
            el.remove(c)
        elif c.tag == 'body':
            _prune(c, pred)

def _is_mark(name):
    return any(t in name for t in MARK)

def part_body(name, dynamic):
    src = [b for b in root().find('worldbody').iter('body') if b.get('name') == name][0]
    b = copy.deepcopy(src)
    _prune(b, lambda g: _is_mark(g.get('name', '')) or g.get('type') == 'mesh')
    for g in b.iter('geom'):
        g.attrib.pop('material', None)
    if not dynamic:
        for j in [c for c in b if c.tag == 'freejoint']:
            b.remove(j)
    return b

HULL_ATTRS = dict(group='3', contype='2', conaffinity='11', friction='1.7 0.015 0.001', condim='4',
                  solref='.008 1', solimp='.95 .995 .0005', priority='0', rgba='0.79 0.78 0.72 1')


def hull_mesh_assets(hull_dir, part):
    """<mesh> asset elements for a hull set (file paths absolute)."""
    import os
    from hulls import HullSet
    hs = HullSet(hull_dir)
    return [ET.Element('mesh', name=f'{part}_hullmesh_{i:03d}', file=os.path.abspath(f))
            for i, f in enumerate(hs.files)]


def hull_geoms(hull_dir, part):
    """Collidable mesh geoms of a hull-set part, attributes as the pipeline's hull geoms (mesh_parts scene), mass per
    hull from mass.json (the body has no inertial: its mass is the sum of its geoms)."""
    from hulls import HullSet
    hs = HullSet(hull_dir)
    ms = hs.masses()
    out = []
    for i, m in enumerate(ms):
        g = ET.Element('geom', name=f'{part}_hull_{i:03d}', type='mesh', mesh=f'{part}_hullmesh_{i:03d}',
                       mass=repr(float(m)), **HULL_ATTRS)
        out.append(g)
    return out


def world_elements(active, dynamic, hull_dir=None):
    """Static rack, hall and the other parts; `active` is the part under test (dynamic or static).
    hull_dir: if given, the active part's collidable geoms are its hull set instead of its boxes."""
    out = []
    for c in root().find('worldbody'):
        n = c.get('name', '')
        if c.tag == 'body' and n in ('assembly_hall', 'source_cart'):
            b = copy.deepcopy(c)
            _prune(b, lambda g: g.get('type') == 'mesh' or g.get('mesh') is not None)
            for g in b.iter('geom'):
                g.attrib.pop('material', None)
            for j in [x for x in b if x.tag in ('joint', 'freejoint')]:
                b.remove(j)
            out.append(b)
        elif c.tag == 'geom' and n == 'floor':
            g = copy.deepcopy(c); g.attrib.pop('material', None); out.append(g)
        elif c.tag == 'body' and n.startswith('part_') and n.count('_') == 1:
            if hull_dir and n == active:
                b = part_body(n, dynamic)
                for g in [x for x in b if x.tag == 'geom']:
                    b.remove(g)
                for g in hull_geoms(hull_dir, n):
                    b.append(g)
                out.append(b)
            else:
                out.append(part_body(n, dynamic and n == active))
    return out


def hull_scene_xml(scene_xml, hull_dir, part, out_path):
    """Recorded scene.xml with the active part's collidable geoms replaced by its hull set (same body, same pose
    and joints). Robot and other parts are unchanged. Written to out_path; returns out_path."""
    tree = ET.parse(scene_xml)
    r = tree.getroot()
    b = [x for x in r.find('worldbody').iter('body') if x.get('name') == part][0]
    for g in [x for x in b if x.tag == 'geom']:
        b.remove(g)
    for j in [x for x in b if x.tag == 'inertial']:
        b.remove(j)                                   # mass from the hull geoms, as the pipeline does
    for g in hull_geoms(hull_dir, part):
        b.append(g)
    asset = r.find('asset')
    if asset is None:
        asset = ET.SubElement(r, 'asset')
    for e in hull_mesh_assets(hull_dir, part):
        asset.append(e)
    import os
    tmp = f'{out_path}.{os.getpid()}.tmp'          # per-process temp, then atomic replace (pool workers race here)
    tree.write(tmp)
    os.replace(tmp, out_path)
    return out_path

def part_boxes(name):
    """Collidable box geoms of a part in its body frame: list of (centre, rotation, half sizes)."""
    b = [x for x in root().find('worldbody').iter('body') if x.get('name') == name][0]
    boxes = []
    for g in b.iter('geom'):
        if _is_mark(g.get('name', '')) or g.get('type') != 'box' or g.get('contype', '1') == '0':
            continue
        c = np.array([float(v) for v in g.get('pos', '0 0 0').split()])
        e = [float(v) for v in g.get('euler', '0 0 0').split()]
        R = Rot.from_euler('xyz', e).as_matrix()
        h = np.array([float(v) for v in g.get('size').split()])
        boxes.append((c, R, h))
    return boxes

def seat_pose(name):
    """World position and yaw of a part's seat in the recorded scene."""
    b = [x for x in root().find('worldbody').iter('body') if x.get('name') == name][0]
    pos = np.array([float(v) for v in b.get('pos').split()])
    e = [float(v) for v in b.get('euler', '0 0 0').split()]
    assert abs(e[0]) < 1e-9 and abs(e[1]) < 1e-9, 'seat must be yaw-only'
    return pos, e[2]

def skipped_collidable():
    """Marker geoms that would have collided (contype != 0): reported, not modelled."""
    n = 0
    for b in root().find('worldbody').iter('body'):
        if b.get('name', '').startswith('part_') and b.get('name').count('_') == 1:
            for g in b.iter('geom'):
                if _is_mark(g.get('name', '')) and g.get('contype', '1') != '0':
                    n += 1
    return n
