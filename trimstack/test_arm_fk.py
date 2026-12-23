"""S0-16 B2: the arm model from an exported design tree (no scene.xml) equals the model built from the workcell scene.xml.
Env: TRIM_ROOT (workcell root), TRIM_DESIGN_DIR (an empty directory; the export is written there). Skips print SKIP, never PASS."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
from trimstack import arm_fk  # noqa: E402


class Skip(Exception):
    pass


def test_arm_model_from_exported_design_tree_matches_scene_xml():
    root = os.environ.get('TRIM_ROOT'); target = os.environ.get('TRIM_DESIGN_DIR')
    if not root or not target:
        raise Skip('TRIM_ROOT / TRIM_DESIGN_DIR unset')
    from trimstack.sensor_contract import design_tree
    if os.listdir(target):
        raise Skip('TRIM_DESIGN_DIR not empty')
    exp = design_tree(root, target)
    assert not os.path.exists(os.path.join(exp, 'scene.xml')), 'the export must not contain scene.xml'
    ref = arm_fk.build_arm_model(root)
    new = arm_fk.build_arm_model_from_design(str(exp))
    assert new.ngeom == ref.ngeom, (new.ngeom, ref.ngeom)
    bid_n = new.body(arm_fk.PART_BODY).id; bid_r = ref.body(arm_fk.PART_BODY).id
    assert abs(new.body_mass[bid_n] - ref.body_mass[bid_r]) < 1e-9, (new.body_mass[bid_n], ref.body_mass[bid_r])
    assert np.allclose(new.body_ipos[bid_n], ref.body_ipos[bid_r], atol=1e-9)
    assert np.allclose(new.body_inertia[bid_n], ref.body_inertia[bid_r], atol=1e-9)
    assert new.nv == ref.nv and new.nu == ref.nu
    kg, com = arm_fk.part_scene_json(str(exp))
    assert abs(kg - 0.135) < 1e-9 and np.allclose(com, ref.body_ipos[bid_r], atol=1e-6)
    print('design model: %d geoms, part mass %.4f kg, COM %s' % (new.ngeom, new.body_mass[bid_n], np.round(new.body_ipos[bid_n], 4).tolist()))


if __name__ == '__main__':
    try:
        test_arm_model_from_exported_design_tree_matches_scene_xml()
        print('PASS test_arm_model_from_exported_design_tree_matches_scene_xml')
    except Skip as s:
        print('SKIP test_arm_model_from_exported_design_tree_matches_scene_xml (%s)' % s)
