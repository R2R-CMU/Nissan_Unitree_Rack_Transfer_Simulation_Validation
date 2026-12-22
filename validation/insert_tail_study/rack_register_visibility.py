"""Visibility table and overlay images for dumped frames (NOTES 39bn, task 6). Offline; truth is used only for the
scoring column 'agree at truth' and to place the predicted rack; the estimator is not run here.

Usage: rack_register_visibility.py --root DIR --dump NAME=FILE.npz [--dump ...] --store DIR [--png]
Writes a JSON summary to stdout and, with --png, one overlay image per dump into --store.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack import rack_register as rr  # noqa: E402
from validation.insert_tail_study import rack_register_study as rs  # noqa: E402
import mujoco as mj  # noqa: E402


def analyse(root, npz_path):
    d = np.load(npz_path)
    truth = json.load(open(npz_path + '.truth.json'))['truth']
    m = mj.MjModel.from_xml_path(str(Path(root) / 'g1_free.xml'))
    rack = rs.rack_boxes(m)
    robot = rr.Robot(xml_path=str(Path(root) / 'g1_free.xml'), camera='g1_head_rgb', hand_body=rs.HAND_BODY,
                     held_body=rs.PART_BODY)
    pol = robot.policy()
    fr = rr.Frame(depth=d['depth'][0], joints=d['joints'], height_m=float(d['heights'][0]),
                  roll_rad=float(d['rolls'][0]), pitch_rad=float(d['pitches'][0]), hand_T_part=d['hand_T_part'])
    O_L, D_L, z = rr._frame_rays(robot, pol, fr)
    h = float(d['heights'][0])
    th = np.array([truth['x'], truth['y'], truth['yaw']])
    O, D, b = rr._pose_rays(O_L, D_L, th, h)
    t, n = rr.raycast(rack, O, D)
    fin = np.isfinite(t)
    tau = rr._tau(z)
    agree = fin & (np.abs(z - t) <= tau)
    cls = dict(front=int(np.sum(fin & (np.abs(n[:, 0]) > .5))), side=int(np.sum(fin & (np.abs(n[:, 1]) > .5))),
               top_bottom=int(np.sum(fin & (np.abs(n[:, 2]) > .5))))
    rows, summ = rr._stats(rack, th, [(O_L, D_L, z)], h)
    sig = summ.get('sig')
    return dict(valid_rays=int(len(z)), predicted_hits=int(fin.sum()), agree_at_truth=int(agree.sum()),
                agree_fraction=float(agree.sum() / max(fin.sum(), 1)), classes=cls,
                sigma_mm_deg=None if sig is None else [float(sig[0] * 1000), float(sig[1] * 1000),
                                                       float(np.degrees(sig[2]))],
                rms_mm=None if summ.get('rms') is None else float(summ['rms'] * 1000)), (O_L, D_L, z, t, fin, agree, d)


def rack_render_at(root, pol, robot, frame_fr, truth, h):
    """Rack-only depth render (geom group 5) at the truth pose, the level attitude of the frame, in the image grid."""
    m, dd = pol['model'], pol['data']
    from scipy.spatial.transform import Rotation
    dd.qpos[:] = 0.
    dd.qpos[0:3] = [truth['x'], truth['y'], h]
    q_t = Rotation.from_euler('xyz', [frame_fr.roll_rad, frame_fr.pitch_rad, truth['yaw']]).as_quat()
    dd.qpos[3:7] = [q_t[3], q_t[0], q_t[1], q_t[2]]
    dd.qpos[7:50] = np.asarray(frame_fr.joints, float)
    mj.mj_kinematics(m, dd)
    opt = mj.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[5] = 1
    r = mj.Renderer(m, height=robot.shape[0], width=robot.shape[1], max_geom=8000)
    r.update_scene(dd, camera=robot.camera, scene_option=opt)
    r.enable_depth_rendering()
    out = r.render().copy()
    r.disable_depth_rendering()
    return out


def overlay(path, obs, pred):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ok = (obs > .15) & (obs < 3.) & (pred > .15) & (pred < 3.)
    err = np.where(ok, (obs - pred) * 1000., np.nan)
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.4))
    ax[0].imshow(obs, cmap='viridis')
    ax[0].set_title('observed depth (frame 0)')
    ax[1].imshow(np.where(pred < 3., pred, np.nan), cmap='viridis')
    ax[1].set_title('rack CAD render at truth')
    im = ax[2].imshow(err, cmap='coolwarm', vmin=-20, vmax=20)
    ax[2].set_title('observed minus CAD (mm)')
    fig.colorbar(im, ax=ax[2])
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', required=True)
    ap.add_argument('--dump', action='append', default=[])
    ap.add_argument('--store', default='')
    ap.add_argument('--png', action='store_true')
    args = ap.parse_args()
    out = {}
    for item in args.dump:
        name, path = item.split('=', 1)
        res, extra = analyse(args.root, path)
        path_ = path
        out[name] = res
        if args.png and args.store:
            O_L, D_L, z, t, fin, agree, d = extra
            fr0 = rr.Frame(depth=d['depth'][0], joints=d['joints'], height_m=float(d['heights'][0]),
                           roll_rad=float(d['rolls'][0]), pitch_rad=float(d['pitches'][0]))
            pred = rack_render_at(args.root, rr.Robot(xml_path=str(Path(args.root) / 'g1_free.xml'), camera='g1_head_rgb',
                                                      hand_body=rs.HAND_BODY, held_body=rs.PART_BODY).policy(),
                                  rr.Robot(xml_path=str(Path(args.root) / 'g1_free.xml'), camera='g1_head_rgb',
                                           hand_body=rs.HAND_BODY, held_body=rs.PART_BODY), fr0,
                                  json.load(open(path + '.truth.json'))['truth'], float(d['heights'][0]))
            overlay(str(Path(args.store) / ('vis_%s.png' % name)), d['depth'][0], pred)
    print(json.dumps(out, indent=1, sort_keys=True))


if __name__ == '__main__':
    main()
