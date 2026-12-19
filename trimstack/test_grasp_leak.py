"""Leak guard for the carry gravity-reference knob. The grasp direction must come from the nominal hand model at the
candidate's commanded closure and the part's in-hand pose. The policy never receives simulator contacts (see
sensor_contract.public_job), so the policy path must not read contacts, normal_part or contact literals.
Run from the repo root: PYTHONPATH=. python -B trimstack/test_grasp_leak.py"""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = [ROOT / 'carry.py', ROOT / 'carry_plan.py']
# Earlier literal normals (medians of sim contact logs), as exact text.
FORBIDDEN = [('0.757', '-0.632'), ('-0.264', '0.929'), ('-0.789', '0.614'), ('0.75', '-0.64'), ('-0.30', '0.93'), ('-0.80', '0.61')]
# Contact-derived inputs: simulator contact arrays, library contact records, evaluation-only modules.
CONTACT_READS = re.compile(r"\.contact\b|\.ncon\b|\bchar_eval\b|\bCharEval\b|\[\s*['\"](contacts|normal_part)['\"]\s*\]|\bnormal_part\b")


def main():
    texts = {p.name: p.read_text() for p in SRC}
    for name, t in texts.items():
        assert 'GRASP_NORMALS' not in t, name + ': contact-derived normal table present'
        m = CONTACT_READS.search(t)
        assert not m, name + ': contact-derived input in the policy path: %r' % m.group(0)
        for a, b in FORBIDDEN:
            pat = r'\[\s*%s\s*,\s*%s\s*,' % (re.escape(a), re.escape(b))
            assert not re.search(pat, t), name + ': contact-derived literal [%s, %s, ...]' % (a, b)
    assert 'self._planner.grasp_normal(qh, self.pick.candidate' in texts['carry.py'], \
        'normal must come from the nominal-model pad geometry at the selected candidate closure'
    assert 'def grasp_normal(self, q_hold, candidate, digit)' in texts['carry_plan.py']
    print('grasp leak guard: ok')


if __name__ == '__main__':
    main()
