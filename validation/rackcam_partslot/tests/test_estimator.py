"""Unit tests on the synthetic box scene (simulation only). Run from validation/rackcam_partslot:
    python -B -m unittest discover -s tests -t .
"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import cam  # noqa: E402
import cad  # noqa: E402
import estimator as E  # noqa: E402
import noise as N  # noqa: E402
from tests import synth  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

CAM_NOM = cam.look_at((-0.5, -0.3, 1.45), (0.03, 0.0, 1.1))   # oblique: front, top and side faces visible
PART0 = np.eye(4)
PART0[:3, 3] = synth.SLOT_C
P_LOCAL = np.array([0.06, 0.0, 0.0])   # leading (max x) end of the box in the part frame


def lead_point(T):
    return P_LOCAL


class Bench:
    def __init__(self, xml=None):
        path = xml or synth.xml_path()
        self.est = cad.CadScene(path, 'part_T', 'part_T_skin', hide_other_parts=True)
        self.tru = cad.CadScene(path, 'part_T', 'part_T_skin', hide_other_parts=False)
        self.q = np.zeros(self.est.m.nq)

    def observe(self, Ct, T_part, noisy=None):
        self.tru.set_robot_qpos(self.q)
        self.tru.set_part(T_part)
        z = self.tru.cast(Ct)['z'].reshape(cam.H, cam.W)
        if noisy is not None:
            z = N.stereo_noise(z, noisy)
        return z

    def run(self, z, T_start, C_nom=CAM_NOM):
        return E.estimate(self.est, z, C_nom, self.q, T_start)


def shifted(T, d):
    U = np.eye(4)
    U[:3, 3] = d
    return U @ T


class EstimatorSynthetic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bench = Bench()

    def err(self, T_est, T_true):
        return cam.pose_error(T_est, T_true, P_LOCAL)

    def test_zero_noise_true_start_is_exact(self):
        b = self.bench
        z = b.observe(CAM_NOM, PART0)
        r = b.run(z, PART0)
        lead, orig, rot = self.err(r['T'], PART0)
        self.assertTrue(r['ok'], r['reasons'])
        self.assertLess(lead, 0.05)
        self.assertLess(orig, 0.05)
        self.assertLess(rot, 0.01)

    def test_planted_five_mm_shift_is_measured_as_five_mm(self):
        b = self.bench
        T_shift = shifted(PART0, [0.005, 0.0, 0.0])
        z = b.observe(CAM_NOM, T_shift)
        r = b.run(z, PART0)
        self.assertTrue(r['ok'], r['reasons'])
        d = np.linalg.norm(r['T'][:3, 3] - PART0[:3, 3]) * 1e3
        self.assertAlmostEqual(d, 5.0, delta=0.2)

    def test_mount_error_cancels_with_rack_fit(self):
        b = self.bench
        rng = np.random.default_rng(1)
        for _ in range(3):
            Ct = N.mount_error(rng, 2.0, 0.2, CAM_NOM)
            z = b.observe(Ct, PART0)
            r = b.run(z, PART0)
            self.assertTrue(r['ok'], r['reasons'])
            lead, _, _ = self.err(r['T'], PART0)
            self.assertLess(lead, 0.3, 'mount error not cancelled: %.3f mm' % lead)

    def test_start_five_mm_and_2p5_deg_converges(self):
        b = self.bench
        z = b.observe(CAM_NOM, PART0)
        Ts = shifted(PART0, [0.005, 0.0, 0.0])
        Ts[:3, :3] = Rot.from_rotvec(np.radians([0.0, 0.0, 2.5]) ).as_matrix()
        r = b.run(z, Ts)
        self.assertTrue(r['ok'], r['reasons'])
        lead, _, _ = self.err(r['T'], PART0)
        self.assertLess(lead, 0.5)

    def test_absent_part_is_refused(self):
        b = self.bench
        far = shifted(PART0, [-5.0, 0.0, 0.0])
        z = b.observe(CAM_NOM, far)
        r = b.run(z, PART0)
        self.assertFalse(r['ok'], 'absent part was accepted')

    def test_wrong_start_20mm_is_not_accepted_as_good(self):
        b = self.bench
        z = b.observe(CAM_NOM, PART0)
        Ts = shifted(PART0, [0.02, 0.0, 0.0])
        r = b.run(z, Ts)
        if r['ok']:
            lead, _, rot = self.err(r['T'], PART0)
            self.assertLessEqual(lead, 3.0, 'wrong basin accepted: %.2f mm' % lead)

    def test_robot_occluder_partly_hides_part(self):
        xml = synth.XML.replace('pos="-0.25 0.8 1.1"', 'pos="-0.25 0.05 1.1"')
        import tempfile
        fd, p = tempfile.mkstemp(suffix='.xml')
        with os.fdopen(fd, 'w') as f:
            f.write(xml)
        try:
            b = Bench(p)
            z = b.observe(CAM_NOM, PART0)
            r = b.run(z, PART0)
            self.assertTrue(r['ok'], r['reasons'])
            lead, _, _ = self.err(r['T'], PART0)
            self.assertLess(lead, 0.5)
        finally:
            os.remove(p)


class Leakage(unittest.TestCase):
    """The estimator side must not import truth, trajectories or scoring code."""
    FORBIDDEN = ('truth', 'trajectory', 'score', 'states', 'eval_', 'trim_root', 'g1_free')

    def test_estimator_modules_do_not_read_truth(self):
        for name in ('estimator.py', 'cad.py', 'cam.py'):
            with open(os.path.join(ROOT, name)) as f:
                src = f.read()
            for line in src.splitlines():
                s = line.strip()
                if s.startswith('import ') or s.startswith('from '):
                    for bad in self.FORBIDDEN:
                        self.assertNotIn(bad, s, '%s imports %s' % (name, s))



if __name__ == '__main__':
    unittest.main()
