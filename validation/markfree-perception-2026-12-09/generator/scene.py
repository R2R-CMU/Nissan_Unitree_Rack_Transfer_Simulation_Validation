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

def world_elements(active, dynamic):
    """Static rack, hall and the other parts; `active` is the part under test (dynamic or static)."""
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
            out.append(part_body(n, dynamic and n == active))
    return out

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
