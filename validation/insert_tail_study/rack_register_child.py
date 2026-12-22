"""Leakage child for trimstack/rack_register.py (NOTES 39bn). Imports only the estimator, numpy and mujoco.

Reads a bundle (JSON path given as the only argument). The bundle holds the policy-side inputs only: depth frames,
encoder joints, heights, IMU roll and pitch, in-hand estimates, the rack boxes, the robot XML path and the
commanded stand-off. A labelled 'truth' key may be present; this child never reads it. Prints one JSON line
with the estimate (sorted keys, fixed float format) so the parent can compare bytes.

Run as:  python -I -B rack_register_child.py BUNDLE.json
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack import rack_register as rr  # noqa: E402


def load(bundle_path):
    b = json.load(open(bundle_path))
    d = np.load(b['npz'])
    frames = []
    for i in range(d['depth'].shape[0]):
        frames.append(rr.Frame(depth=d['depth'][i].astype(np.float32), joints=d['joints'], height_m=float(d['heights'][i]),
                               roll_rad=float(d['rolls'][i]), pitch_rad=float(d['pitches'][i]),
                               hand_T_part=d['hand_T_part']))
    rack = rr.Rack(centres=np.asarray(b['rack']['centres'], float), halves=np.asarray(b['rack']['halves'], float))
    robot = rr.Robot(xml_path=b['robot_xml'], camera=b['camera'], hand_body=b['hand_body'], held_body=b['held_body'])
    return frames, rack, robot, float(b['stand'])


def main():
    frames, rack, robot, stand = load(sys.argv[1])
    est = rr.register_base(frames, rack, robot, stand)
    keys = ('ok', 'reason', 'x_m', 'y_m', 'yaw_rad', 'sigma')
    out = {k: (None if est[k] is None else (est[k] if isinstance(est[k], (str, bool)) else
                                            ([float('%.12g' % v) for v in est[k]] if isinstance(est[k], list) else float('%.12g' % est[k]))))
           for k in keys}
    sys.stdout.write(json.dumps(out, sort_keys=True) + '\n')


if __name__ == '__main__':
    main()
