"""Tests for trimstack.rest_pose (NOTES 55.7). Run: python -m trimstack.test_rest_pose ROOT
ROOT is the workcell root (scene.json and part CAD). Nothing here reads a run folder."""
import builtins
import os
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import rest_pose as RP


def _pose(roll, z):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('x', roll, degrees=True).as_matrix()
    T[2, 3] = z
    return T


def _cand(roll, z, score, gate=True, sig_rot=0.2, sig_z=0.5):
    return dict(T=_pose(roll, z), score=score, gate=gate, sig_rot=sig_rot, sig_z=sig_z)


def test_decision_table():
    rest = ((-1.97, 1.1423, 40), (-21.5, 1.185, 1))
    assert RP.rule_R2([_cand(-1.97, 1.1423, 1.0), _cand(1.7, 1.146, 0.9)], rest)[0] == 'accept'
    assert RP.rule_R2([_cand(-1.97, 1.1423, 1.0, gate=False)], rest)[2] == 'rest pose consistent, gates refused'
    assert RP.rule_R2([_cand(-30.0, 1.16, 1.0)], rest)[2] == 'no rest pose'
    # Two rest poses both consistent with one candidate: refuse, never choose.
    close = ((-1.97, 1.1423, 10), (-2.5, 1.1423, 5))
    assert RP.rule_R2([_cand(-2.2, 1.1423, 1.0, sig_rot=0.4)], close)[2] == 'two rest poses'


def test_merge_of_close_classes():
    # Merge rule: centres within 2 x the mounting amplitude in roll and height are one class.
    merged = RP.merge_classes([(-1.9, 1.1423, 10), (-1.97, 1.1424, 5), (-21.5, 1.185, 2)])
    assert len(merged) == 2 and merged[0][2] == 15


def test_hang_slot_not_supported(root):
    assert RP.rest_supported(root, 'S08') is True
    assert RP.rest_supported(root, 'S13') is False


def test_leakage(root):
    """rest_set may open only files under the workcell root or system and library files. Checked with a
    Python audit hook (pathlib, io and MuJoCo file reads that go through Python are audited); the mesh files
    named in the model are checked separately to lie under the root."""
    root = str(Path(root).resolve())
    allowed_lib = ('/usr', '/proc', '/sys', '/etc', '/dev', sys.prefix, os.path.expanduser('~/.local'))
    seen = []
    bad = []

    def hook(event, args):
        if event == 'open' and args and isinstance(args[0], (str, bytes, os.PathLike)):
            p = os.fsdecode(args[0]) if not isinstance(args[0], int) else ''
            if not p:
                return
            p = str(Path(p).resolve()) if os.path.isabs(p) else p
            seen.append(p)
            if not (p.startswith(root) or p.startswith(allowed_lib)):
                bad.append(p)
    RP._CACHE.clear()
    sys.addaudithook(hook)
    a = RP.rest_set(root, 'S08')
    assert not bad, 'rest_set opened files outside the workcell root: %s' % bad[:5]
    inp = RP._inputs(root, 'S08')
    assert all(str((Path(root) / f).resolve()).startswith(root) for f, _ in inp['collision'])
    RP._CACHE.clear()
    b = RP.rest_set(root, 'S08')
    assert a == b and len(a) >= 1
    assert not any(('shelf' in p or 'config.json' in p or 'state.json' in p) for p in seen)


if __name__ == '__main__':
    root = sys.argv[1] if len(sys.argv) > 1 else os.environ['TRIM_ROOT']
    test_decision_table()
    test_merge_of_close_classes()
    test_hang_slot_not_supported(root)
    test_leakage(root)
    print('rest_pose tests passed')
