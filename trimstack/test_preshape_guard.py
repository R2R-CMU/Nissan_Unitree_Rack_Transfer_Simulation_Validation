"""The index pre-shape is a dev-only knob. It must be zero unless explicitly set, and no
station or engine configuration may set it, so it cannot ship silently."""
import os, subprocess, sys, unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

class PreshapeGuard(unittest.TestCase):
    def test_default_is_zero(self):
        env = {k: v for k, v in os.environ.items() if k != 'TRIM_PRESHAPE_DEV'}
        code = 'import trimstack.motion as m; print(m.PRESHAPE_INDEX_FRAC)'
        out = subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, env=env,
                             capture_output=True, text=True, check=True).stdout.strip()
        self.assertEqual(float(out), 0.0)

    def test_no_release_config_sets_it(self):
        allowed = {'motion.py', 'station.py', 'test_preshape_guard.py'}  # station.py only refuses to start when set
        hits = []
        for path in list((ROOT / 'trimstack').rglob('*.py')) + list((ROOT / 'trimstack').glob('*.service')):
            if path.name in allowed:
                continue
            text = path.read_text(errors='ignore')
            for knob in ('TRIM_PRESHAPE_DEV', 'TRIM_PAD_STOP_DEV', 'TRIM_PAD_MODE'):
                if knob in text and path.name not in ('motion.py', 'station.py', 'test_preshape_guard.py'):
                    hits.append(path.name + ':' + knob)
        self.assertEqual(hits, [], 'TRIM_PRESHAPE_DEV must not be set outside motion.py: ' + ', '.join(hits))

if __name__ == '__main__':
    unittest.main()
