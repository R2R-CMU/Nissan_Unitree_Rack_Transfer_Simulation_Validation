"""Bit-by-bit comparison of two legs-bench npz outputs (all arrays, same keys, same shapes, identical bytes).
Usage: compare_bitwise.py A.npz B.npz [--common]   (exit 0 when identical; wall_s excluded)
--common: compare only the keys both files have (bench9d adds pelvis0 and rack_shift to the bench9c output); the keys present in one file only are listed.
Without --common, a different key set is a failure."""
import sys
import numpy as np

COMMON = '--common' in sys.argv
args = [x for x in sys.argv[1:] if x != '--common']
a, b = np.load(args[0], allow_pickle=True), np.load(args[1], allow_pickle=True)
ok = True
IGNORE = {'wall_s'}              # wall-clock seconds of the run: differs by design
if sorted(a.files) != sorted(b.files):
    extra = sorted(set(a.files) ^ set(b.files))
    if COMMON: print('keys in one file only (not compared):', extra)
    else: print('key sets differ:', extra); ok = False
if not (set(a.files) & set(b.files)) - IGNORE: print('no common keys: nothing compared'); sys.exit(1)
for k in sorted((set(a.files) & set(b.files)) - IGNORE):
    x, y = a[k], b[k]
    same = x.shape == y.shape and x.dtype == y.dtype and x.tobytes() == y.tobytes()
    if not same:
        ok = False
        if x.shape == y.shape and x.dtype.kind in 'fc':
            print('DIFF', k, 'max abs', float(np.max(np.abs(x - y))))
        else:
            print('DIFF', k, 'shape/dtype', x.shape, y.shape, x.dtype, y.dtype)
print(('IDENTICAL (common arrays except wall_s, bytes)' if COMMON else 'IDENTICAL (all arrays except wall_s, bytes)') if ok else 'NOT IDENTICAL')
sys.exit(0 if ok else 1)
