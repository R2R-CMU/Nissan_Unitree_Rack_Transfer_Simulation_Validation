"""Every trimstack module reads only names it defines or imports (review 2026-12-23: carry._start_dest read a bare
DEST_WINDOW_BAND that exists only in navigation, which crashed the first close-out run at the destination start)."""
import glob, os, subprocess, sys, unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class UndefinedNames(unittest.TestCase):
    def test_no_undefined_global_in_any_module(self):
        files = sorted(glob.glob(os.path.join(ROOT, 'trimstack', '*.py')))
        check = os.path.join(ROOT, 'trimstack', 'undefnames_check.py')
        p = subprocess.run([sys.executable, '-B', '-I', check] + files, capture_output=True, text=True, timeout=110)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn('undefined 0', p.stdout)


if __name__ == '__main__':
    unittest.main()
