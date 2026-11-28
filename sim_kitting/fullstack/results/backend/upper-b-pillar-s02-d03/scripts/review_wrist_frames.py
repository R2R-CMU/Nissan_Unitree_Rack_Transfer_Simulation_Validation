from pathlib import Path
import sys, mujoco, numpy as np, cv2, json
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from r2r_upper_mouth import MouthOptics, rotation_error

register_nissan_parts()
p = Path(sys.argv[1])
m = mujoco.MjModel.from_xml_path(str(p / "scene.xml"))
d = mujoco.MjData(m)
a = np.load(p / "trajectory.npz")
eye = MouthOptics(m)
w = m.site("grasp_center").id
Q = placement_rotation("lh_upper_b_pillar")
full = rz(YAW["target"]) @ Q
rows = []
tiles = []
for t in (28.0, 30.0, 30.8, 31.5, 32.0, 32.26, 32.32, 33.58, 34.36, 36.78):
    i = np.argmin(abs(a["time"] - t))
    d.qpos[:] = a["qpos"][i]
    mujoco.mj_forward(m, d)
    b = d.site_xmat[w].reshape(3, 3)
    obs = eye.read(d, b.T @ full, "lh_upper_b_pillar")
    ref = d.xmat[m.body("part_02").id].reshape(3, 3)
    print(
        float(a["time"][i]),
        (
            obs[2],
            obs[3],
            round(np.degrees(rotation_error(full, b @ obs[1])), 2),
            round(np.degrees(rotation_error(ref, b @ obs[1])), 2),
        )
        if obs
        else None,
        round(np.degrees(rotation_error(full, ref)), 2),
    )

    row = {
        "sim_seconds": float(a["time"][i]),
        "measured_camera": obs[2] if obs else None,
        "marker_pixels": obs[3] if obs else None,
        "measured_deg": round(float(np.degrees(rotation_error(full, b @ obs[1]))), 2)
        if obs
        else None,
        "scored_deg": round(float(np.degrees(rotation_error(full, ref))), 2),
    }
    rows.append(row)
    if obs is not None and t in (30.0, 32.0, 33.58):
        eye.r.update_scene(d, camera=obs[2], scene_option=eye.options)
        im = cv2.cvtColor(eye.r.render(), cv2.COLOR_RGB2BGR)
        tile = cv2.copyMakeBorder(
            im, 42, 0, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25)
        )
        cv2.putText(
            tile,
            f"{t:.2f} s   Wrist RGB-D   Measured angle {row['measured_deg']:.1f} deg",
            (14, 27),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (245, 245, 245),
            1,
            cv2.LINE_AA,
        )
        tiles.append(tile)
Path("/tmp/r2r-upper-original-optics.json").write_text(json.dumps(rows, indent=2))
cv2.imwrite("/tmp/r2r-upper-original-optics.jpg", np.vstack(tiles))
eye.r.close()
