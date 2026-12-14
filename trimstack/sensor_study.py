"""Controlled sensor-configuration captures and evaluation (simulation only).

rack_capture: destination occupancy from one fixed rack camera (configuration C). It follows
dest_vision_test.capture: the same occupancy pattern, perturbation draws and settle sequence,
but renders one view per (pattern, perturbation) from the variant camera instead of 18
head docks. Only packets, specs and a separate truth file are written.

rack_evaluate: runs dest_vision.classify on every rack-camera packet with the camera's own
transform and the empty map rendered from that camera.

Ground truth never reaches classify. Development seeds only unless the caller passes a
reserved held-out seed (see validation/sensors/PLAN.json).
"""
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from . import dest_vision as DV
from .dest_vision_test import DIDS, PATTERNS, build_model, park
from .motion import observe_qpos
from .vision import intrinsics


def _pose_matrix(cam):
    """Camera-to-world transform for a MuJoCo camera (OpenCV axes, x right, y down, z forward)."""
    T = np.eye(4)
    T[:3, :3] = cam.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
    T[:3, 3] = cam.xpos
    return T


def rack_capture(variant_root, out, rng_seed, pattern_names, cam_name):
    root = Path(variant_root).resolve()
    out = Path(out)
    assert not out.exists()
    (out / 'packets').mkdir(parents=True)
    m, target = build_model(root)
    d = mj.MjData(m)
    rng = np.random.default_rng(rng_seed)
    qadr = {did: m.jnt_qposadr[m.body('dp_' + did).jntadr[0]] for did in DIDS}
    dadr = {did: m.jnt_dofadr[m.body('dp_' + did).jntadr[0]] for did in DIDS}
    intr = intrinsics((540, 960))
    truth = {}
    with mj.Renderer(m, width=960, height=540, max_geom=9000) as renderer:
        for pname in pattern_names:
            occ = [PATTERNS[pname](i, rng) for i in range(18)]
            for pert in (False, True):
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
                # q is the policy-side (nominal) robot pose. dq is the simulated robot, perturbed on
                # the perturbed draws. The empty map uses q, as in dest_vision_test.
                q = hold.copy()
                dq = hold.copy()
                if pert:
                    dq[:2] += rng.uniform(-.002, .002, 2)
                    dq[3:7] = (Rotation.from_euler('z', rng.uniform(-.18, .18), degrees=True) *
                               Rotation.from_quat(hold[3:7], scalar_first=True)).as_quat(scalar_first=True)
                d.qpos[:50] = dq
                for did in DIDS:
                    d.qpos[qadr[did]:qadr[did] + 7] = settled[did]
                mj.mj_forward(m, d)
                renderer.disable_depth_rendering()
                renderer.update_scene(d, camera=cam_name)
                rgb = renderer.render()
                renderer.enable_depth_rendering()
                renderer.update_scene(d, camera=cam_name)
                depth = renderer.render()
                renderer.disable_depth_rendering()
                if pert:
                    depth = depth + rng.normal(0, .0006, depth.shape)
                    depth[rng.random(depth.shape) < .05] = 0.
                    rgb = np.clip(rgb.astype(float) * rng.uniform(.78, 1.15) +
                                  rng.normal(0, 2, rgb.shape), 0, 255).astype(np.uint8)
                Tc = np.linalg.inv(_pose_matrix(d.cam(cam_name)))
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
                name = f'{pname}_{"p" if pert else "n"}_{cam_name}'
                spec = dict(root=str(root), slot='D09', T_camera_rack=Tc.tolist(), K=intr.tolist(),
                            now_s=0., frame_s=0., camera=cam_name)
                truth[name] = dict(pattern=pname, perturbed=pert, camera=cam_name,
                                   occupied={did: bool(occ[i]) for i, did in enumerate(DIDS)}, T=gts)
                np.savez(out / 'packets' / (name + '.npz'), rgb=rgb, depth=depth,
                         spec=json.dumps(spec), q=q)
            print('rendered', pname, flush=True)
    (out / 'truth.json').write_text(json.dumps(truth))


def rack_evaluate(variant_root, out, cam_name):
    from .vision_test import score
    root = Path(variant_root).resolve()
    out = Path(out)
    truth = json.loads((out / 'truth.json').read_text())
    rows = []
    for name, tr in sorted(truth.items()):
        a = np.load(out / 'packets' / (name + '.npz'), allow_pickle=False)
        spec = json.loads(str(a['spec']))
        q = np.asarray(a['q'])
        rgb, depth = a['rgb'], a['depth']
        K = np.asarray(spec['K'])
        expected, geom, points = DV.expected_depth(root, q, K, depth.shape, cam_name)
        for did in DIDS:
            res = DV.classify(rgb, depth, spec, expected, geom, points, did)
            row = dict(name=name, pattern=tr['pattern'], perturbed=tr['perturbed'], opening=did,
                       truth='occupied' if tr['occupied'][did] else 'empty',
                       decision=res['decision'], reason=res['registration']['reason'])
            gt = tr['T'][did]
            if gt is not None and res['decision'] == 'occupied':
                e = score(np.array(res['T_camera_part']), np.array(gt))
                row.update(mm=e['mm'], deg=e['deg'])
            rows.append(row)
    (out / 'rack_rows.json').write_text(json.dumps(rows, indent=1, default=float))
    return rows


def summarize_rows(rows):
    """Destination rates: empty proven, false empty, false occupied, correct pose."""
    empties = [r for r in rows if r['truth'] == 'empty']
    occ = [r for r in rows if r['truth'] == 'occupied']
    proven = sum(r['decision'] == 'empty' for r in empties)
    false_occ = sum(r['decision'] in ('occupied', 'occupied_no_pose') for r in empties)
    false_empty = sum(r['decision'] == 'empty' for r in occ)
    pose_ok = [r for r in occ if r['decision'] == 'occupied' and r.get('mm') is not None
               and r['mm'] < 10 and r['deg'] < 5]
    return dict(n=len(rows), empty_n=len(empties), empty_proven=proven,
                empty_proven_rate=round(proven / max(1, len(empties)), 4),
                empty_as_occupied=false_occ, occupied_n=len(occ), occupied_as_empty=false_empty,
                occupied_correct_pose=len(pose_ok), occupied_correct_pose_rate=round(len(pose_ok) / max(1, len(occ)), 4))



def observation_qpos(root, slot):
    """Observe stance with the right arm at the slot's reach posture, as in vision_test.capture_stress."""
    root = Path(root).resolve()
    reach = json.loads((root / 'reach.json').read_text())
    s = next(x for x in reach['slots'] if x['id'] == slot)
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    q = observe_qpos(root, slot)
    for j, angle in zip(reach['arm_order'], s['arm_rad'][0]):
        q[m.joint(j).qposadr[0]] = angle
    return q


def wrist_stress_capture(variant_root, out, slots_sel, rng_seed, draws, cam_name):
    """Source-pose stress set from a body camera. Same draw order as vision_test.capture_stress
    so that scenes match the head set for the same seed; only the camera and spec differ."""
    from .vision import _design
    from .vision_test import transform
    root = Path(variant_root).resolve()
    out = Path(out)
    assert not out.exists()
    (out / 'packets').mkdir(parents=True)
    slots, _ = _design(str(root))
    reach = json.loads((root / 'reach.json').read_text())
    fixtures = json.loads((root / 'reports/fixtures_5090.json').read_text())['runs']
    states = [next(r['slots'] for r in fixtures if r['case'] == 'source' and r['seed'] == sd)
              for sd in (None, 13, 17, 31)]
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    d = mj.MjData(m)
    rng = np.random.default_rng(rng_seed)
    truth = {}
    intr = intrinsics((540, 960))
    with mj.Renderer(m, width=960, height=540, max_geom=8000) as renderer:
        for k in range(draws):
            slots0 = states[k % len(states)]
            for sid in slots_sel:
                i = next(j for j, x in enumerate(reach['slots'][:30]) if x['id'] == sid)
                s = reach['slots'][i]
                name = f'stress{k:02d}_{sid}'
                q = observation_qpos(root, sid)
                for j, angle in zip(reach['arm_order'], s['arm_rad'][0]):
                    q[m.joint(j).qposadr[0]] = angle
                d.qpos[:50] = q
                d.qpos[:2] += rng.uniform(-.002, .002, 2)
                d.qpos[3:7] = (Rotation.from_euler('z', rng.uniform(-.18, .18), degrees=True) *
                               Rotation.from_quat(q[3:7], scalar_first=True)).as_quat(scalar_first=True)
                d.qpos[50:] = np.ravel([r['final_qpos'] for r in slots0])
                absent = (k % 4 == 3)
                if absent:
                    d.qpos[50 + 7 * i] = 3.
                for offset in range(50, m.nq, 7):
                    yaw = rng.uniform(-.00872, .00872)
                    d.qpos[offset:offset + 2] += rng.uniform(-.002, .002, 2)
                    d.qpos[offset + 3:offset + 7] = (Rotation.from_euler('z', np.degrees(yaw), degrees=True) *
                                                     Rotation.from_quat(d.qpos[offset + 3:offset + 7], scalar_first=True)).as_quat(scalar_first=True)
                mj.mj_forward(m, d)
                renderer.disable_depth_rendering()
                renderer.update_scene(d, camera=cam_name)
                rgb = renderer.render()
                renderer.enable_depth_rendering()
                renderer.update_scene(d, camera=cam_name)
                depth = renderer.render()
                depth += rng.normal(0, .0006, depth.shape)
                depth[rng.random(depth.shape) < .05] = 0.
                rgb = np.clip(rgb.astype(float) * rng.uniform(.78, 1.15) + rng.normal(0, 2, rgb.shape), 0, 255).astype(np.uint8)
                # Policy-side camera pose: forward kinematics of the nominal encoder pose q, not the
                # perturbed simulator base. The head spec in vision_test also uses nominal q.
                dn = mj.MjData(m)
                dn.qpos[:] = m.qpos0
                dn.qpos[:50] = q
                mj.mj_forward(m, dn)
                cam = dn.cam(cam_name)
                Twc = np.eye(4)
                Twc[:3, :3] = cam.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                Twc[:3, 3] = cam.xpos
                Tc = np.linalg.inv(Twc)
                part = d.body('part_' + sid)
                Tw = np.eye(4)
                Tw[:3, :3] = part.xmat.reshape(3, 3)
                Tw[:3, 3] = part.xpos
                # Truth uses the simulated camera, as vision_test.capture_stress does, because the
                # estimator fits points measured in the true camera frame.
                Ttrue = np.eye(4)
                Ttrue[:3, :3] = d.cam(cam_name).xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                Ttrue[:3, 3] = d.cam(cam_name).xpos
                gt = np.linalg.inv(Ttrue) @ Tw
                spec = dict(root=str(root), slot=sid, T_camera_rack=Tc.tolist(), K=intr.tolist(),
                            now_s=0., frame_s=0., camera=cam_name)
                truth[name] = {'absent': absent, 'part': slots[sid]['part'],
                               'T': gt.tolist() if not absent else None}
                np.savez(out / 'packets' / (name + '.npz'), rgb=rgb, depth=depth, spec=json.dumps(spec))
            print('rendered draw', k, flush=True)
    (out / 'truth.json').write_text(json.dumps(truth))


def wrist_stress_evaluate(out):
    from .vision import estimate
    from .vision_test import score
    out = Path(out)
    truth = json.loads((out / 'truth.json').read_text())
    rows = []
    for name, gt in sorted(truth.items()):
        a = np.load(out / 'packets' / (name + '.npz'), allow_pickle=False)
        r = estimate(a['rgb'], a['depth'], json.loads(str(a['spec'])))
        e = score(np.array(r['T_camera_part']), np.array(gt['T'])) if r['ok'] and not gt['absent'] else {}
        rows.append(dict(name=name, slot=name.split('_')[1], absent=gt['absent'], ok=r['ok'],
                         reason=r['reason'], **e))
    (out / 'stress.json').write_text(json.dumps(rows, indent=1, allow_nan=False))
    present = [r for r in rows if not r['absent']]
    acc = [r for r in present if r['ok']]
    return dict(present=len(present), accepted=len(acc),
                within_10mm_5deg=sum(r['mm'] < 10 and r['deg'] < 5 for r in acc),
                absent=sum(r['absent'] for r in rows), false_positive=sum(r['ok'] for r in rows if r['absent']),
                refused=len(present) - len(acc))
