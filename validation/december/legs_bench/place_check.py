"""Independent placement check of a bench recording: the project's place_eval.score for opening D01.
Needs the trimstack package of the release code (env RELEASE_CODE) and the workcell folder (env TRIM_ROOT).
usage: place_check.py CASE.npz   (prints the score as JSON; the field 'placed' is the verdict)
A moved rack (rack_shift in the file) is handled by moving the part poses into the frame of the moved rack."""
import sys, os, json, numpy as np, mujoco as mj
sys.path.insert(0, os.environ['RELEASE_CODE'])
from trimstack import place_eval as PE, insert_bench as IB
R = os.environ['TRIM_ROOT']; z = np.load(sys.argv[1], allow_pickle=True)
bm = mj.MjModel.from_xml_path(R + '/g1_free.xml'); a = bm.jnt_qposadr[bm.body_jntadr[bm.body('part_S15').id]]; t = z['t']; poses = z['qpos'][:, a:a + 7]
if 'rack_shift' in z.files and np.any(z['rack_shift']):                  # part poses into the frame of the moved rack
    from scipy.spatial.transform import Rotation as Rot
    s = z['rack_shift']; ry = Rot.from_euler('z', s[2], degrees=True); piv = np.r_[z['pelvis0'][:2], 0.0]; poses = poses.copy(); poses[:, :3] = ry.inv().apply(poses[:, :3] - piv - np.array([s[0], s[1], 0]) / 1e3) + piv
    qn = (ry.inv() * Rot.from_quat(poses[:, [4, 5, 6, 3]])).as_quat(); poses[:, 3:] = qn[:, [3, 0, 1, 2]]
V = IB.part_vertices(bm); slots = IB.dest_slots(R); touch = bool('hand_part_N' in z.files and z['hand_part_N'][-1].sum() > 0) or 'hand_part_N' not in z.files
r = PE.score(V, t, poses, slots['D01'], slots=list(slots.values()), robot_touching=touch, warnings=0); r.pop('gaps', None); print(json.dumps({k: v for k, v in r.items()}, indent=0, default=str)[:1800])
