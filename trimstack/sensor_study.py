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
        e = {}
        if r['ok'] and not gt['absent']:
            e = score(np.array(r['T_camera_part']), np.array(gt['T']))
            w = score(np.array(r['T_camera_part']), np.array(gt['T_world_nominal']))
            e.update(world_mm=w['mm'], world_deg=w['deg'])
        rows.append(dict(name=name, slot=name.split('_')[1], absent=gt['absent'], ok=r['ok'],
                         reason=r['reason'], **e))
    (out / 'stress.json').write_text(json.dumps(rows, indent=1, allow_nan=False))
    present = [r for r in rows if not r['absent']]
    acc = [r for r in present if r['ok']]
    return dict(present=len(present), accepted=len(acc),
                within_10mm_5deg=sum(r['mm'] < 10 and r['deg'] < 5 for r in acc),
                world_within_10mm_5deg=sum(r['world_mm'] < 10 and r['world_deg'] < 5 for r in acc),
                world_max_mm=round(max((r['world_mm'] for r in acc), default=0.), 2),
                absent=sum(r['absent'] for r in rows), false_positive=sum(r['ok'] for r in rows if r['absent']),
                refused=len(present) - len(acc))


def _quat_from_rotvec(rv):
    from scipy.spatial.transform import Rotation as R
    return R.from_rotvec(rv).as_quat(scalar_first=True)


def stress_capture(root_model, out, cam_name, slots_sel, rng_seed, draws, calib_rng_seed=None,
                   stress_rng_seed=None, calibrated=False, dropout=.05, occlusion=False,
                   latency_s=0.):
    """Source-pose stress set from one camera, with optional calibration and stress cases.

    Scene draws (base, parts, sensor noise) use rng_seed in the same order as
    vision_test.capture_stress, so head (g1_free camera) and body-camera sets share scenes.
    Calibration draws use calib_rng_seed and stress draws (dropout, finger-like occlusion) use
    stress_rng_seed, so they never shift the scene draws.

    Calibration: the simulated camera extrinsics are offset by +-2 mm and +-0.5 deg per axis,
    and the intrinsic focal length by +-1 percent. The policy spec uses the nominal model.
    Latency: the frame is latency_s old when the estimator sees it (age gate is 150 ms).
    """
    from .vision import _design
    root = Path(root_model).resolve()
    out = Path(out)
    assert not out.exists()
    (out / 'packets').mkdir(parents=True)
    slots, _ = _design(str(root))
    reach = json.loads((root / 'reach.json').read_text())
    fixtures = json.loads((root / 'reports/fixtures_5090.json').read_text())['runs']
    states = [next(r['slots'] for r in fixtures if r['case'] == 'source' and r['seed'] == sd)
              for sd in (None, 13, 17, 31)]
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    m0 = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))   # nominal model for the policy spec
    cid = m.cam(cam_name).id
    nom_pos, nom_quat, nom_fovy = m.cam_pos[cid].copy(), m.cam_quat[cid].copy(), m.cam_fovy[cid]
    d = mj.MjData(m)
    dn = mj.MjData(m0)
    rng = np.random.default_rng(rng_seed)
    crng = np.random.default_rng(calib_rng_seed if calib_rng_seed is not None else rng_seed + 7)
    srng = np.random.default_rng(stress_rng_seed if stress_rng_seed is not None else rng_seed + 13)
    intr = intrinsics((540, 960))
    truth = {}
    with mj.Renderer(m, width=960, height=540, max_geom=8000) as renderer:
        for k in range(draws):
            slots0 = states[k % len(states)]
            for sid in slots_sel:
                i = next(j for j, x in enumerate(reach['slots'][:30]) if x['id'] == sid)
                s = reach['slots'][i]
                name = f'stress{k:02d}_{sid}'
                q = observation_qpos(root, sid)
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
                # Calibration of the simulated camera for this view (separate generator).
                if calibrated:
                    e_t = crng.uniform(-.002, .002, 3)
                    e_r = crng.uniform(-np.deg2rad(.5), np.deg2rad(.5), 3)
                    m.cam_pos[cid] = nom_pos + e_t
                    m.cam_quat[cid] = (Rotation.from_quat(nom_quat, scalar_first=True) *
                                       Rotation.from_rotvec(e_r)).as_quat(scalar_first=True)
                    m.cam_fovy[cid] = nom_fovy * (1 + crng.uniform(-.01, .01))
                else:
                    m.cam_pos[cid], m.cam_quat[cid], m.cam_fovy[cid] = nom_pos, nom_quat, nom_fovy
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
                if dropout > .05:
                    depth[srng.random(depth.shape) < dropout - .05] = 0.
                if occlusion:
                    # Synthetic finger-like occluder: a skin-coloured rectangle covering 10-25 percent
                    # of the frame, at a random place in the lower-middle, with no depth returned.
                    h, w = depth.shape
                    fh, fw = int(h * srng.uniform(.25, .45)), int(w * srng.uniform(.15, .25))
                    y0, x0 = srng.integers(h // 3, h - fh), srng.integers(0, w - fw)
                    depth[y0:y0 + fh, x0:x0 + fw] = 0.
                    rgb[y0:y0 + fh, x0:x0 + fw] = (200, 160, 130)
                # Policy-side camera pose: nominal model, nominal encoder pose q.
                dn.qpos[:] = m0.qpos0
                dn.qpos[:50] = q
                mj.mj_forward(m0, dn)
                cam0 = dn.cam(cam_name)
                Twc = np.eye(4)
                Twc[:3, :3] = cam0.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                Twc[:3, 3] = cam0.xpos
                Tc = np.linalg.inv(Twc)
                # Truth from the simulated (possibly miscalibrated) camera.
                cam = d.cam(cam_name)
                Ttrue = np.eye(4)
                Ttrue[:3, :3] = cam.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                Ttrue[:3, 3] = cam.xpos
                part = d.body('part_' + sid)
                Tw = np.eye(4)
                Tw[:3, :3] = part.xmat.reshape(3, 3)
                Tw[:3, 3] = part.xpos
                gt = np.linalg.inv(Ttrue) @ Tw
                spec = dict(root=str(root), slot=sid, T_camera_rack=Tc.tolist(), K=intr.tolist(),
                            now_s=float(latency_s), frame_s=0., camera=cam_name)
                # World-level truth in the policy's nominal camera frame. This includes the
                # calibration and base errors, which the camera-relative truth above hides.
                gt_world = np.linalg.inv(Twc) @ Tw
                truth[name] = {'absent': absent, 'part': slots[sid]['part'],
                               'T': gt.tolist() if not absent else None,
                               'T_world_nominal': gt_world.tolist() if not absent else None}
                np.savez(out / 'packets' / (name + '.npz'), rgb=rgb, depth=depth, spec=json.dumps(spec))
            print('rendered draw', k, flush=True)
    m.cam_pos[cid], m.cam_quat[cid], m.cam_fovy[cid] = nom_pos, nom_quat, nom_fovy
    (out / 'truth.json').write_text(json.dumps(truth))


def _apply_cam_calibration(m, cid, nom, crng, calibrated):
    nom_pos, nom_quat, nom_fovy = nom
    if calibrated:
        e_t = crng.uniform(-.002, .002, 3)
        e_r = crng.uniform(-np.deg2rad(.5), np.deg2rad(.5), 3)
        m.cam_pos[cid] = nom_pos + e_t
        m.cam_quat[cid] = (Rotation.from_quat(nom_quat, scalar_first=True) *
                           Rotation.from_rotvec(e_r)).as_quat(scalar_first=True)
        m.cam_fovy[cid] = nom_fovy * (1 + crng.uniform(-.01, .01))
    else:
        m.cam_pos[cid], m.cam_quat[cid], m.cam_fovy[cid] = nom_pos, nom_quat, nom_fovy


def dest_matched_capture(variant_root, out, scene_seed, view_seed, patterns, cams, calibrated=False):
    """Destination views from several cameras on the SAME settled scenes.

    Scene draws (occupancy, part shifts, settle) come only from scene_seed. Robot-pose and
    image-noise draws come from view_seed. Calibration draws come from a third generator.
    cams: list of camera names. The head camera is taken at the D09 hold stance, as a single
    view. Poses are scored against world truth in the nominal camera frame.
    """
    from .dest_vision_test import build_model, PATTERNS, park, DIDS
    from .vision import make_spec
    root = Path(variant_root).resolve()
    out = Path(out)
    assert not out.exists()
    (out / 'packets').mkdir(parents=True)
    m, target = build_model(root)
    m0, _ = build_model(root)
    d = mj.MjData(m)
    d0 = mj.MjData(m0)
    srng = np.random.default_rng(scene_seed)
    vrng = np.random.default_rng(view_seed)
    crng = np.random.default_rng(view_seed + 101)
    qadr = {did: m.jnt_qposadr[m.body('dp_' + did).jntadr[0]] for did in DIDS}
    dadr = {did: m.jnt_dofadr[m.body('dp_' + did).jntadr[0]] for did in DIDS}
    noms = {}
    for cam in cams:
        cid = m.cam(cam).id
        noms[cam] = (cid, (m.cam_pos[cid].copy(), m.cam_quat[cid].copy(), m.cam_fovy[cid]))
    truth = {}
    with mj.Renderer(m, width=960, height=540, max_geom=9000) as renderer:
        for pname in patterns:
            occ = [PATTERNS[pname](i, srng) for i in range(18)]
            for pert in (False, True):
                hold = observe_qpos(root, 'D09')
                d.qpos[:50] = hold
                for i, did in enumerate(DIDS):
                    a = qadr[did]
                    if not occ[i]:
                        d.qpos[a:a + 3] = park(i)
                        continue
                    shift = srng.uniform(-.002, .002, 2) if pert else np.zeros(2)
                    yaw = srng.uniform(-np.deg2rad(.5), np.deg2rad(.5)) if pert else 0.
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
                for cam in cams:
                    cid, nom = noms[cam]
                    _apply_cam_calibration(m, cid, nom, crng, calibrated)
                    # Policy-side robot pose q is nominal. The simulated robot is dq, perturbed on pert.
                    q = hold.copy()
                    dq = hold.copy()
                    if pert:
                        dq[:2] += vrng.uniform(-.002, .002, 2)
                        dq[3:7] = (Rotation.from_euler('z', vrng.uniform(-.18, .18), degrees=True) *
                                   Rotation.from_quat(hold[3:7], scalar_first=True)).as_quat(scalar_first=True)
                    d.qpos[:50] = dq
                    for did in DIDS:
                        d.qpos[qadr[did]:qadr[did] + 7] = settled[did]
                    mj.mj_forward(m, d)
                    renderer.disable_depth_rendering()
                    renderer.update_scene(d, camera=cam)
                    rgb = renderer.render()
                    renderer.enable_depth_rendering()
                    renderer.update_scene(d, camera=cam)
                    depth = renderer.render()
                    renderer.disable_depth_rendering()
                    if pert:
                        depth = depth + vrng.normal(0, .0006, depth.shape)
                        depth[vrng.random(depth.shape) < .05] = 0.
                        rgb = np.clip(rgb.astype(float) * vrng.uniform(.78, 1.15) +
                                      vrng.normal(0, 2, rgb.shape), 0, 255).astype(np.uint8)
                    # Policy-side camera from the nominal model at the nominal pose.
                    dn_q = m0.qpos0.copy()
                    dn_q[:50] = q
                    d0.qpos[:] = dn_q
                    mj.mj_forward(m0, d0)
                    c0 = d0.cam(cam)
                    Tnom = np.eye(4)
                    Tnom[:3, :3] = c0.xmat.reshape(3, 3) @ np.diag([1., -1, -1])
                    Tnom[:3, 3] = c0.xpos
                    intr = intrinsics((540, 960))
                    spec = dict(root=str(root), slot='D09', T_camera_rack=np.linalg.inv(Tnom).tolist(),
                                K=intr.tolist(), now_s=0., frame_s=0., camera=cam)
                    gts = {}
                    for i, did in enumerate(DIDS):
                        if not occ[i]:
                            gts[did] = None
                            continue
                        part = d.body('dp_' + did)
                        Tw = np.eye(4)
                        Tw[:3, :3] = part.xmat.reshape(3, 3)
                        Tw[:3, 3] = part.xpos
                        gts[did] = (np.linalg.inv(Tnom) @ Tw).tolist()
                    name = f'{pname}_{"p" if pert else "n"}_{cam}'
                    truth[name] = dict(pattern=pname, perturbed=pert, camera=cam,
                                       occupied={did: bool(occ[i]) for i, did in enumerate(DIDS)}, T=gts)
                    np.savez(out / 'packets' / (name + '.npz'), rgb=rgb, depth=depth,
                             spec=json.dumps(spec), q=q)
                    _apply_cam_calibration(m, cid, nom, crng, False)
            print('rendered', pname, flush=True)
    (out / 'truth.json').write_text(json.dumps(truth))


def dest_matched_evaluate(variant_root, out):
    from .vision import intrinsics as _k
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
        expected, geom, points = DV.expected_depth(root, q, K, depth.shape, tr['camera'])
        for did in DIDS:
            res = DV.classify(rgb, depth, spec, expected, geom, points, did)
            row = dict(name=name, camera=tr['camera'], pattern=tr['pattern'], perturbed=tr['perturbed'],
                       opening=did, truth='occupied' if tr['occupied'][did] else 'empty',
                       decision=res['decision'], reason=res['registration']['reason'])
            gt = tr['T'][did]
            if gt is not None and res['decision'] == 'occupied':
                e = score(np.array(res['T_camera_part']), np.array(gt))
                row.update(mm=e['mm'], deg=e['deg'])
            rows.append(row)
    (out / 'matched_rows.json').write_text(json.dumps(rows, indent=1, default=float))
    return rows
