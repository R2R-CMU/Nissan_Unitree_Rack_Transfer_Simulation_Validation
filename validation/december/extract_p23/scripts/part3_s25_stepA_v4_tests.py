"""v4 tests: (1) planted fault: a controller copy that reads 0.65 (simulator friction value) must be flagged;
(2) clean controller passes; (3) identity: with the observer off, the v3 law gives bit-identical leg torques (test_ext.py)."""
import re, sys, os, shutil, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
CTRL = [os.path.join(HERE, 'part3_s25_pull_observer.py')]
BENCH_CTRL = os.environ.get('V4_BENCH', os.path.join(HERE, 'part3_s25_stepA_hold_v4.py'))
PAT = re.compile(r'0\.65|\.65\b|2\.93|geom_friction|friction_coef|mu_shelf|SHELF_MU')
def flagged(paths):
    hits = []
    for p in paths:
        for i, line in enumerate(open(p), 1):
            code = line.split('#')[0]                              # comments allowed
            if PAT.search(code): hits.append((p, i, code.strip()))
    return hits
clean = flagged(CTRL)
print('TEST 1 clean controller (pullest.py): hits =', len(clean), 'PASS' if not clean else 'FAIL %s' % clean)
tmp = tempfile.mkdtemp(prefix='planted_')
planted = os.path.join(tmp, 'pullest_planted.py')
s = open(CTRL[0]).read().replace('return float(np.clip(self.r, self.cap[0], self.cap[1]))', 'return float(np.clip(0.65 * self.r, self.cap[0], self.cap[1]))')
open(planted, 'w').write(s)
hits = flagged([planted])
print('TEST 2 planted fault (reads 0.65): flagged =', bool(hits), 'PASS' if hits else 'FAIL')
bench = flagged([BENCH_CTRL]) if os.path.exists(BENCH_CTRL) else [('missing',0,'')]
print('TEST 3 bench v4 control path (full lines) has no 0.65, .65, 2.93 or friction term:', 'PASS' if not bench else 'FAIL %s' % bench)
shutil.rmtree(tmp)
import sys as _sys
_sys.exit(0 if all(k for k in [not clean, bool(hits), not bench]) else 1)
