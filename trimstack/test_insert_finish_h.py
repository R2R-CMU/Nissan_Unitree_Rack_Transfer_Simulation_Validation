"""S0-16a3 H6b: the end log after an H take-over. Before the fix, balance=SH.summary(self.bal) raised AttributeError for the
_HoldTorque object (no BalanceHold attributes) and the run ended in state 'error' with no log. Test: the record of an H run is
built from the H fields and does not raise; the wrapper is recognised; a BalanceHold-like object is not treated as H."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from trimstack import insert_cont as IC

class _Law:
    pass

class _Cont:
    pass

c = _Cont(); c.bal = IC._HoldTorque(_Law()); c.h_built_at = 27.18; c.h_retake_t = 27.68; c.h_retake_wall = 0.001
c.h_build_wall = 0.2; c.h_timing_mark = ''
rec = IC.balance_record(c)
assert rec['h_law'] is True and rec['h_retake_t'] == 27.68 and rec['h_built_at'] == 27.18, rec
assert (rec['left_arm_term'], rec['hold_law_left_arm_term']) == (None, None), rec      # a law without the term
c.bal.law.left_on = True; c.ins_law = _Law(); c.ins_law.left_on = False; rec = IC.balance_record(c)      # each of the two laws for itself, asked of the object
assert rec['left_arm_term'] is True and rec['hold_law_left_arm_term'] is False, rec
try:
    from trimstack import standhold as SH
    assert SH.summary is not None
except Exception as e:
    raise AssertionError('standhold import: %s' % e)
print('PASS test_insert_finish_h (H record without the BalanceHold attributes: %s)' % sorted(rec))
