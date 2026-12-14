"""Destination occupancy evaluation. Simulated head camera at each of the 18 destination docks.

capture: builds one scene with all 18 destination openings (part bodies added to the
release MJCF), settles present parts with the robot held, then renders from each dock.
Truth is written to a separate file. Only packets and specs are given to the classifier.
evaluate: runs dest_vision.classify on every packet and reports the confusion matrix,
pose errors and the "registration failed never reads as empty" check.
"""
import argparse, copy, json, time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from .motion import observe_qpos
from .vision import make_spec, _design
from .vision_test import score
from . import dest_vision as DV

PATTERNS = {
    'empty': lambda i, r: False,
    'full': lambda i, r: True,
    'alt': lambda i, r: i % 2 == 0,
    'rand': lambda i, r: bool(r.random() < .5),
}
DIDS = [f'D{i:02d}' for i in range(1, 19)]


def park(i):
    """Off-scene, mutually separated position for an absent opening's placeholder body."""
    return [-3., .5 * i, 8.]


def build_model(root):
    root = Path(root).resolve()
    text = (root / 'g1_free.xml').read_text().replace('meshdir="."', f'meshdir="{root}"')
    tree = ET.fromstring(text)
    world = tree.find('worldbody')
    tmpl = {'part2': next(b for b in world.iter('body') if b.get('name') == 'part_S01'),
            'part3': next(b for b in world.iter('body') if b.get('name') == 'part_S30')}
    slots = json.loads((root / 'scene.json').read_text())['racks'][1]['slots']
    target = {s['id']: s['target'] for s in slots}
    part_of = {s['id']: s['part'] for s in slots}
    for did in DIDS:
        b = copy.deepcopy(tmpl[part_of[did]])
        b.set('name', 'dp_' + did)
        b.set('pos', ' '.join(f'{x:.6f}' for x in target[did]))
        b.set('quat', '1 0 0 0')
        for j in b.iter('freejoint'):
            j.set('name', 'dp_' + did + '_free')
        for g in b.iter('geom'):
            if g.get('name'):
                g.set('name', 'dp_' + did + '_' + g.get('name').split('_', 2)[-1])
        world.append(b)
    m = mj.MjModel.from_xml_string(ET.tostring(tree, encoding='unicode'))
    return m, target


STANCE_OFFSET = dict(dx=-.3, waist_pitch=-.3, waist_yaw=-.3)


def stance_qpos(root):
    """One destination observation stance from encoders and FK only: step back with the
    base and turn the torso so the head sees the rack upper and lower rows fully."""
    q = observe_qpos(root, 'D09')
    q[0] += STANCE_OFFSET['dx']
    q[21] = STANCE_OFFSET['waist_pitch']
    q[19] = STANCE_OFFSET['waist_yaw']
    return q


def capture(root, out, rng_seed, pattern_names, stance=False):
    root = Path(root).resolve()
    out = Path(out)
    assert not out.exists()
    (out / 'packets').mkdir(parents=True)
    m, target = build_model(root)
    d = mj.MjData(m)
    rng = np.random.default_rng(rng_seed)
    jid = {did: m.body('dp_' + did).jntadr[0] for did in DIDS}
    qadr = {did: m.jnt_qposadr[jid[did]] for did in DIDS}
    dadr = {did: m.jnt_dofadr[jid[did]] for did in DIDS}
    truth = {}
    with mj.Renderer(m, width=960, height=540, max_geom=9000) as renderer:
        for pname in pattern_names:
            occ = [PATTERNS[pname](i, rng) for i in range(18)]
            for pert in (False, True):
                # Settle present parts with the robot held at the neutral dock.
                hold = observe_qpos(root, 'D09')
                d.qpos[:50] = hold
                for i, did in enumerate(DIDS):
                    a = qadr[did]
                    if not occ[i]:
                        d.qpos[a:a + 3] = park(i)
                        continue
                    shift = rng.uniform(-.002, .002, 2) if pert else np.zeros(2)
                    yaw = rng.uniform(-np.deg2rad(.5), np.deg2rad(.5)) if pert else 0.
                    d.qpos[a:a + 3] = [target[did][0] + shift[0], target[did][1] + shift[1], target[did][2]]
                    d.qpos[a + 3:a + 7] = Rotation.from_euler('z', yaw).as_quat(scalar_first=True)
                mj.mj_forward(m, d)
                for _ in range(600):
                    d.qpos[:50] = hold
                    d.qvel[:50] = 0.
                    for i, did in enumerate(DIDS):
                        if not occ[i]:
                            d.qpos[qadr[did]:qadr[did] + 3] = park(i)
                            d.qvel[dadr[did]:dadr[did] + 6] = 0.
                    mj.mj_step(m, d)
                settled = {did: d.qpos[qadr[did]:qadr[did] + 7].copy() for did in DIDS}
                for k, dock in enumerate(['STANCE'] if stance else DIDS):
                    q = stance_qpos(root) if stance else observe_qpos(root, dock)
                    dq = q.copy()
                    if pert:
                        dq[:2] += rng.uniform(-.002, .002, 2)
                        dq[3:7] = (Rotation.from_euler('z', rng.uniform(-.18, .18), degrees=True) *
                                   Rotation.from_quat(q[3:7], scalar_first=True)).as_quat(scalar_first=True)
                    d.qpos[:50] = dq
                    for did in DIDS:
                        d.qpos[qadr[did]:qadr[did] + 7] = settled[did]
                    mj.mj_forward(m, d)
                    renderer.disable_depth_rendering()
                    renderer.update_scene(d, camera='g1_head_rgb')
                    rgb = renderer.render()
                    renderer.enable_depth_rendering()
                    renderer.update_scene(d, camera='g1_head_rgb')
                    depth = renderer.render()
                    renderer.disable_depth_rendering()
                    if pert:
                        depth = depth + rng.normal(0, .0006, depth.shape)
                        depth[rng.random(depth.shape) < .05] = 0.
                        rgb = np.clip(rgb.astype(float) * rng.uniform(.78, 1.15) +
                                      rng.normal(0, 2, rgb.shape), 0, 255).astype(np.uint8)
                    spec = make_spec(root, 'D09', q)
                    cam = d.cam('g1_head_rgb')
                    Twc = np.eye(4)
                    Twc[:3, :3] = cam.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                    Twc[:3, 3] = cam.xpos
                    Tc = np.linalg.inv(Twc)
                    name = f'{pname}_{"p" if pert else "n"}_{dock}'
                    gts = {}
                    for i, did in enumerate(DIDS):
                        if not occ[i]:
                            gts[did] = None
                            continue
                        part = d.body('dp_' + did)
                        Tw = np.eye(4)
                        Tw[:3, :3] = part.xmat.reshape(3, 3)
                        Tw[:3, 3] = part.xpos
                        gts[did] = (Tc @ Tw).tolist()
                    truth[name] = dict(pattern=pname, perturbed=pert, dock=dock,
                                       occupied={did: bool(occ[i]) for i, did in enumerate(DIDS)},
                                       T=gts, settled_xyz={did: (d.body('dp_' + did).xpos.tolist()
                                       if occ[i] else None) for i, did in enumerate(DIDS)})
                    np.savez(out / 'packets' / (name + '.npz'), rgb=rgb, depth=depth,
                             spec=json.dumps(spec), q=q)
            print('rendered', pname, flush=True)
    (out / 'truth.json').write_text(json.dumps(truth))


def evaluate(root, out):
    root = Path(root).resolve()
    out = Path(out)
    truth = json.loads((out / 'truth.json').read_text())
    rows = []
    t0 = time.perf_counter()
    for name, tr in sorted(truth.items()):
        a = np.load(out / 'packets' / (name + '.npz'), allow_pickle=False)
        spec = json.loads(str(a['spec']))
        q = np.asarray(a['q'])
        rgb, depth = a['rgb'], a['depth']
        K = intrinsics_of(rgb)
        expected, geom, points = DV.expected_depth(root, q, K, depth.shape)
        for did in DIDS:
            res = DV.classify(rgb, depth, spec, expected, geom, points, did)
            gt = tr['T'][did]
            row = dict(name=name, pattern=tr['pattern'], perturbed=tr['perturbed'], dock=tr['dock'],
                       opening=did, truth='occupied' if tr['occupied'][did] else 'empty',
                       decision=res['decision'], reason=res['registration']['reason'],
                       registration=res['registration'],
                       features=res['features'])
            if gt is not None and res['decision'] == 'occupied':
                e = score(np.array(res['T_camera_part']), np.array(gt))
                row.update(mm=e['mm'], deg=e['deg'])
            rows.append(row)
    (out / 'dest_rows.json').write_text(json.dumps(rows, indent=1, default=float))
    print('evaluated', len(rows), 'opening decisions in', round(time.perf_counter() - t0, 1), 's', flush=True)
    return rows


def intrinsics_of(rgb):
    from .vision import intrinsics
    return intrinsics(rgb.shape[:2])


def summarize(rows):
    import collections
    conf = collections.Counter((r['truth'], r['decision']) for r in rows)
    for k in sorted(conf):
        print(f'truth={k[0]:9s} decision={k[1]:16s} n={conf[k]}')
    occ = [r for r in rows if r['truth'] == 'occupied' and r['decision'] == 'occupied' and 'mm' in r]
    if occ:
        ok = sum(r['mm'] < 10 and r['deg'] < 5 for r in occ)
        print('occupied with pose:', len(occ), 'within 10mm/5deg:', ok,
              'p50/p95/max mm', np.round(np.percentile([r['mm'] for r in occ], [50, 95, 100]), 2),
              'max deg', round(max(r['deg'] for r in occ), 2))
    bad_empty = [r for r in rows if r['truth'] == 'occupied' and r['decision'] == 'empty']
    print('occupied read as empty (must be 0):', len(bad_empty))
    print('empty truth read as occupied (false positive):',
          sum(1 for r in rows if r['truth'] == 'empty' and r['decision'] in ('occupied', 'occupied_no_pose')))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--capture', action='store_true')
    ap.add_argument('--rng', type=int, default=101)
    ap.add_argument('--patterns', default='empty,full,alt,rand')
    ap.add_argument('--stance', action='store_true', help='one FK stance view instead of the 18 reach docks')
    a = ap.parse_args()
    if a.capture:
        capture(a.root, a.out, a.rng, a.patterns.split(','), a.stance)
    rows = evaluate(a.root, a.out)
    summarize(rows)
