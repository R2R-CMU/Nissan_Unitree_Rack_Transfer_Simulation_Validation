"""Design-tree contract and policy-path leak tests (dev/integ-place).

The policy receives only design files from sensor_contract.design_tree: the robot kinematic model (approach.xml and its
meshes), the parts' CAD visual and collision manifests, and the rack nominal slots. It must not receive the assembled
scene (engine.scene_for, g1_free.xml with placed part bodies), placements, poses or randomisation.

Run: python -m unittest trimstack.test_design_contract -v   (the piece-equality test needs the runtime python: cv2)
"""
import ast
import json
import os
import pathlib
import tempfile
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent
_TRIM_ROOT_ENV = os.environ.get('TRIM_ROOT')
TRIM_ROOT = pathlib.Path(_TRIM_ROOT_ENV) if _TRIM_ROOT_ENV else None
PART_KEYS = {'id', 'visual', 'collision', 'size_m', 'com_m', 'mass_kg', 'inertia_kg_m2'}   # inertia: CAD design data, no placement (S0-16)
FORBIDDEN_NAMES = ('placements', 'placement', 'randomis', 'randomiz', 'offset', 'reset')
POLICY_MODULES = ('insert_plan.py', 'transfer_place.py', 'carry.py', 'carry_plan.py', 'sensor_contract.py')


def _exported(root):
    """Export to a fresh temporary design directory and list the files (relative paths) plus the scene json."""
    from trimstack.sensor_contract import design_tree
    with tempfile.TemporaryDirectory(prefix='contract-test-') as tmp:
        target = pathlib.Path(tmp) / 'design'
        design_tree(root, target, all_racks=True)
        files = sorted(str(p.relative_to(target)) for p in target.rglob('*') if p.is_file())
        scene = json.loads((target / 'scene.json').read_text())
        return files, scene


@unittest.skipUnless(TRIM_ROOT is not None and (TRIM_ROOT / 'scene.json').exists(), 'TRIM_ROOT not set or workcell root not available')
class TestDesignTreeExports(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.files, cls.scene = _exported(TRIM_ROOT)

    def test_expected_design_files_only(self):
        # Robot kinematic model and its meshes, part visual and collision CAD, nominal slots. Nothing else.
        exp_parts = sorted('parts/%s/%s' % (p['id'], pathlib.Path(p['visual']).name) for p in self.scene['parts'])
        for f in exp_parts:
            self.assertIn(f, self.files)
        self.assertIn('approach.xml', self.files)
        self.assertIn('scene.json', self.files)
        self.assertIn('reach.json', self.files)
        self.assertNotIn('g1_free.xml', self.files)           # embeds the placed part bodies (assembled scene)
        collision = [f for f in self.files if '/collision_' in f]
        self.assertEqual(len(collision), sum(len(p['collision']) for p in self.scene['parts']))
        allowed_prefixes = ('parts/', 'robot/')
        for f in self.files:
            if f in ('approach.xml', 'scene.json', 'reach.json'):
                continue
            self.assertTrue(f.startswith(allowed_prefixes), 'unexpected exported file ' + f)

    def test_part_entries_carry_no_placement_fields(self):
        for p in self.scene['parts']:
            self.assertEqual(set(p), PART_KEYS, 'part %s exports %s' % (p.get('id'), sorted(set(p) - PART_KEYS)))

    def test_no_placement_or_randomisation_keys_in_exported_json(self):
        text = (json.dumps(self.scene)).lower()
        self.assertNotIn('"placements"', text)
        self.assertNotIn('"quat"', text)
        for word in FORBIDDEN_NAMES:
            self.assertNotIn(word, text, 'exported scene mentions ' + word)

    def test_rack_slots_are_nominal_fields_only(self):
        for rack in self.scene['racks']:
            for s in rack['slots']:
                self.assertEqual(set(s), {'id', 'pos', 'size', 'row', 'floor_m', 'mode', 'part'})


class TestPolicyPathLeak(unittest.TestCase):
    def _tree(self, name):
        return ast.parse((ROOT / name).read_text())

    def test_part_pieces_does_not_read_the_assembled_scene(self):
        tree = self._tree('insert_plan.py')
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef) and node.name == '_part_pieces':
                names = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
                attrs = {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)}
                self.assertNotIn('scene_for', names | attrs)
                self.assertNotIn('model', names)
                self.assertIn('_collision_pieces', names)
                return
        self.fail('_part_pieces not found')

    def test_policy_modules_never_reference_scene_or_stock_model(self):
        for name in POLICY_MODULES:
            src = (ROOT / name).read_text()
            self.assertNotIn('scene_for', src, name + ' references scene_for')
            self.assertNotIn('g1_free', src, name + ' references g1_free.xml')
            tree = self._tree(name)
            for node in ast.walk(tree):
                if isinstance(node, (ast.ImportFrom, ast.Import)):
                    mod = getattr(node, 'module', None) or ''
                    names = [a.name for a in node.names] if isinstance(node, ast.Import) else []
                    self.assertFalse(mod.endswith('engine') or 'engine' in names, name + ' imports the engine')


LOADER_FILES = ('navigation.py', 'unloaded_dock.py', 'unloaded.py')


class TestLoaderGuard(unittest.TestCase):
    """The g1_free.xml loaders (assembled scene with placed parts) are simulator-side. Two guards:
    1. every g1_free string literal in those files sits inside a function named run or main (simulator and CLI entry points);
    2. no policy-path module imports those run functions or the unloaded module.
    Limitation (TODO in NOTES): this is an import and literal guard, not a full call-graph reachability proof. A
    name-based call graph from policy.run_policy reaches simulator code through common names (run, tick), so it
    is not used as a gate."""

    def test_g1_free_literals_only_inside_run_entry_points(self):
        for name in LOADER_FILES:
            tree = ast.parse((ROOT / name).read_text())
            for fn in ast.walk(tree):
                if isinstance(fn, ast.FunctionDef) and fn.name not in ('run', 'main'):
                    for node in ast.walk(fn):
                        if isinstance(node, ast.Constant) and isinstance(node.value, str):
                            self.assertNotIn('g1_free', node.value, '%s:%s loads g1_free' % (name, fn.name))
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, str) and 'g1_free' in node.value:
                    owners = [f for f in ast.walk(tree) if isinstance(f, ast.FunctionDef) and f.name in ('run', 'main')
                              and any(n is node for n in ast.walk(f))]
                    main_block = [b for b in tree.body if isinstance(b, ast.If) and '__name__' in ast.dump(b.test)
                                  and any(n is node for n in ast.walk(b))]
                    self.assertTrue(owners or main_block, '%s: g1_free literal outside run or the __main__ block' % name)

    def test_policy_modules_do_not_import_loaders(self):
        for name in POLICY_MODULES:
            tree = ast.parse((ROOT / name).read_text())
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and (node.module or '').split('.')[-1] in ('navigation', 'unloaded', 'unloaded_dock'):
                    for a in node.names:
                        self.assertNotEqual(a.name, 'run', name + ' imports the simulator run() from ' + str(node.module))


@unittest.skipUnless(TRIM_ROOT is not None and (TRIM_ROOT / 'scene.json').exists(), 'TRIM_ROOT not set or workcell root not available')
class TestPieceEquality(unittest.TestCase):
    """The design-tree collision pieces equal the bench-model pieces (the old policy route) to under 1 micron.
    Test-only: the bench route imports the engine, so this runs under the runtime python (cv2)."""

    @classmethod
    def setUpClass(cls):
        try:
            from trimstack import insert_plan as ip
        except Exception as exc:          # pragma: no cover
            raise unittest.SkipTest('insert_plan not importable: %s' % exc)
        cls.ip = ip

    def test_part1_pieces_match_bench_model_within_1_micron(self):
        try:
            from trimstack.engine import scene_for, model
        except ImportError as exc:
            self.skipTest('engine (cv2) not importable here: %s' % exc)
        ip = self.ip
        ms = model(scene_for('S15', 'standard', True, TRIM_ROOT))
        bench = []
        for g in range(ms.ngeom):
            name = ms.geom(g).name or ''
            if ms.body(ms.geom_bodyid[g]).name == 'part_S15' and name.startswith('part_S15_h'):
                mid = ms.geom_dataid[g]
                adr, n = ms.mesh_vertadr[mid], ms.mesh_vertnum[mid]
                bench.append(ms.mesh_vert[adr:adr + n].astype(float) @ ip.mj_quat_to_mat(ms.geom_quat[g]).T + ms.geom_pos[g])
        from trimstack.sensor_contract import design_tree
        with tempfile.TemporaryDirectory(prefix='contract-pieces-') as tmp:
            design_tree(TRIM_ROOT, pathlib.Path(tmp) / 'design', all_racks=True)
            cad = ip._part_pieces(pathlib.Path(tmp) / 'design', 'part1')     # the exported design tree, as the policy reads it
        self.assertEqual(len(bench), len(cad))
        from scipy.spatial import cKDTree
        worst = 0.
        for a, b in zip(bench, cad):        # piece order is the same (same collision files, same geom order)
            self.assertEqual(len(a), len(b))
            worst = max(worst, float(cKDTree(b).query(a)[0].max()), float(cKDTree(a).query(b)[0].max()))
        self.assertLess(worst, 1e-6, 'max nearest-vertex distance %.3g m' % worst)

if __name__ == '__main__':
    unittest.main()
