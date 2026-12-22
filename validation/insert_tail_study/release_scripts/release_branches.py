"""Release knot (83) arm branches from the saved stance sets (arc.py output, 49 starts per knot; passing also needs Jacobian smallest singular value >= 0.045): for each stance file, the number
of branches, those with arm-to-body distance >= 5 mm and joint margin >= 0.03 rad, and the best right wrist yaw margin among them
(the wrist yaw joint limit is -1.614 / 1.614 rad). Waist pitch in these sets is -0.08 (held); waist yaw ramp ends at +0.15 (knot 83);
waist roll ends at the stance roll. Read-only analysis of saved outputs."""
import glob, json, os
import numpy as np
SETS = os.environ['STANCE_SETS']
LIM_WY = (-1.614, 1.614)
out = {}
for f in sorted(glob.glob(os.path.join(SETS, '*.npz'))):
    z = np.load(f)
    m = z['knot'] == int(z['REL'])
    A = z['arm'][m]; dist = z['dist'][m]; mg = z['margin'][m]
    sv = z['sv'][m]
    ok = (dist >= 5.0) & (mg >= 0.03) & (sv >= 0.045)
    wy = A[:, 6]
    margin_wy = np.minimum(wy - LIM_WY[0], LIM_WY[1] - wy)
    name = os.path.basename(f)[:-4]
    best = int(np.argmax(np.where(ok, margin_wy, -1e9))) if ok.any() else None
    out[name] = dict(branches=int(len(A)), passing=int(ok.sum()),
                     best_wrist_yaw_margin_rad=(round(float(margin_wy[best]), 3) if best is not None else None),
                     best_wrist_yaw_rad=(round(float(wy[best]), 3) if best is not None else None),
                     best_arm_rad=([round(float(x), 3) for x in A[best]] if best is not None else None),
                     best_dist_mm=(round(float(dist[best]), 2) if best is not None else None),
                     best_joint_margin_rad=(round(float(mg[best]), 3) if best is not None else None))
    print(name, out[name]['branches'], out[name]['passing'], out[name]['best_wrist_yaw_margin_rad'], out[name]['best_wrist_yaw_rad'], flush=True)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'release_branches.json'), 'w'), indent=1)
