"""Forward-kinematics model for the arm insertion module (S0-15 point 2).

The policy's own model (approach.xml, pick.arm.m) must not contain part bodies (sensor contract). The arm module needs the part's
mesh geoms (part frame) and its mass and centre of mass. This builds approach.xml plus the part body from scene.xml, with identity
placement and no freejoint (the placement is never read from the model: the module takes the part pose from the wrist and W).
Mass and COM come from scene.json (design data), and the test checks they match scene.xml.
"""
import json
import os
import re

import mujoco

PART_BODY = 'part_S15'
PART_PREFIX = 'part1_'


def _part_block(scene_xml):
    start = scene_xml.index('<body name="%s"' % PART_BODY)
    end = scene_xml.index('</body>', start) + len('</body>')
    block = scene_xml[start:end]
    if block.count('<body ') != 1:
        raise ValueError('part body block has nested bodies; not supported')
    block = re.sub(r'<body name="%s"[^>]*>' % PART_BODY, '<body name="%s">' % PART_BODY, block, count=1)
    block = re.sub(r'\s*<freejoint[^>]*/>', '', block)
    return block


def _part_assets(scene_xml):
    return [ln.strip() for ln in scene_xml.splitlines() if re.search(r'<mesh name="%s' % PART_PREFIX, ln)]


def build_arm_model(root):
    """MjModel of approach.xml plus the part body (identity placement) with its mesh assets, read from root."""
    with open(os.path.join(root, 'approach.xml')) as f:
        approach = f.read()
    with open(os.path.join(root, 'scene.xml')) as f:
        scene = f.read()
    if PART_BODY in approach:
        raise ValueError('approach.xml must not contain the part body (sensor contract)')
    block = _part_block(scene)
    assets = _part_assets(scene)
    xml = approach.replace('<asset>', '<asset>\n    ' + '\n    '.join(assets), 1)
    xml = xml.replace('</worldbody>', '    ' + block + '\n  </worldbody>', 1)
    files = {}
    for fn in set(re.findall(r'file="([^"]+)"', xml)):
        with open(os.path.join(root, fn), 'rb') as f:
            files[fn] = f.read()
    return mujoco.MjModel.from_xml_string(xml, assets=files)


def part_scene_json(root):
    """(mass, com) of the part from scene.json (design data)."""
    with open(os.path.join(root, 'scene.json')) as f:
        parts = json.load(f)['parts']
    p = [x for x in parts if x.get('id') == 'part1'][0]
    return float(p['mass_kg']), [float(v) for v in p['com_m']]


def build_arm_model_from_design(root):
    """MjModel of approach.xml plus the part body, built from an exported design tree (design_tree in sensor_contract): scene.json
    (mass, COM, inertia, visual and collision mesh file names), parts/ and approach.xml. No scene.xml (not in the export).
    The geoms match build_arm_model (skin visual, collision meshes with the scene's contact settings), identity placement."""
    with open(os.path.join(root, 'approach.xml')) as f:
        approach = f.read()
    if PART_BODY in approach:
        raise ValueError('approach.xml must not contain the part body (sensor contract)')
    with open(os.path.join(root, 'scene.json')) as f:
        p = [x for x in json.load(f)['parts'] if x.get('id') == 'part1'][0]
    I = p['inertia_kg_m2']
    full = '%r %r %r %r %r %r' % (I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2])
    com = ' '.join('%r' % float(v) for v in p['com_m'])
    assets, geoms = [], []
    assets.append('<mesh name="%svisual" file="%s" inertia="shell" />' % (PART_PREFIX, p['visual']))
    geoms.append('<geom name="%sskin" type="mesh" mesh="%svisual" group="1" rgba="0.125 0.14 0.16 1" contype="0" conaffinity="0" density="0" />'
                 % (PART_PREFIX, PART_PREFIX))
    for i, fn in enumerate(p['collision']):
        assets.append('<mesh name="%sh%d" file="%s" inertia="shell" />' % (PART_PREFIX, i, fn))
        geoms.append('<geom name="%s_h%d" type="mesh" mesh="%sh%d" group="4" rgba="0 0 0 0" contype="2" conaffinity="11" condim="4" '
                     'density="0" friction=".65 .002 .0001" solref=".006 1" solimp=".95 .99 .0005" />' % (PART_BODY, i, PART_PREFIX, i))
    block = ('<body name="%s">\n      <inertial pos="%s" mass="%r" fullinertia="%s" />\n      ' % (PART_BODY, com, float(p['mass_kg']), full)
             + '\n      '.join(geoms) + '\n    </body>')
    xml = approach.replace('<asset>', '<asset>\n    ' + '\n    '.join(assets), 1)
    xml = xml.replace('</worldbody>', '    ' + block + '\n  </worldbody>', 1)
    files = {}
    for fn in set(re.findall(r'file="([^"]+)"', xml)):
        with open(os.path.join(root, fn), 'rb') as f:
            files[fn] = f.read()
    return mujoco.MjModel.from_xml_string(xml, assets=files)
