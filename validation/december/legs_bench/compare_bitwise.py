"""Bit-by-bit comparison of two legs-bench npz outputs (all arrays, same keys, same shapes, identical bytes).
Usage: compare_bitwise.py A.npz B.npz   (exit 0 when identical; wall_s excluded)"""
import sys
import numpy as np

a, b = np.load(sys.argv[1], allow_pickle=True), np.load(sys.argv[2], allow_pickle=True)
ok = True
IGNORE = {'wall_s'}              # wall-clock seconds of the run: differs by design
if sorted(a.files) != sorted(b.files):
    print('key sets differ:', sorted(set(a.files) ^ set(b.files))); ok = False
for k in sorted((set(a.files) & set(b.files)) - IGNORE):
    x, y = a[k], b[k]
    same = x.shape == y.shape and x.dtype == y.dtype and x.tobytes() == y.tobytes()
    if not same:
        ok = False
        if x.shape == y.shape and x.dtype.kind in 'fc':
            print('DIFF', k, 'max abs', float(np.max(np.abs(x - y))))
        else:
            print('DIFF', k, 'shape/dtype', x.shape, y.shape, x.dtype, y.dtype)
print('IDENTICAL (all arrays except wall_s, bytes)' if ok else 'NOT IDENTICAL')
sys.exit(0 if ok else 1)
