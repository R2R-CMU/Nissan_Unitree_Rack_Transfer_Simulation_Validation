"""Evaluator-only contact checks for right-hand manipulation on the G1."""
import numpy as np


_THUMB = frozenset(f'right_hand_thumb_{j}_link' for j in range(3))
_FINGERS = frozenset(f'right_hand_{f}_{j}_link' for f in ('index', 'middle') for j in range(2))


class HandAudit:
    """Latch any left-arm contact with either rack or any part for this trial."""

    def __init__(self, model):
        names = [model.body(i).name for i in range(model.nbody)]
        required = _THUMB | _FINGERS | {'left_shoulder_pitch_link', 'source_cart', 'target_cart'}
        missing = required.difference(names)
        parts = {n for n in names if n == 'part' or n.startswith('part_')}
        if missing or not parts:
            raise ValueError(f'Cannot audit G1 contacts: missing {sorted(missing)}, parts={len(parts)}')

        # MuJoCo orders parents before children. Include descendants of each
        # named root, even if a wrist attachment or rack panel is renamed.
        kind = np.zeros(model.nbody, dtype=np.uint8)
        roots = list(names)
        for i, name in enumerate(names):
            if name == 'left_shoulder_pitch_link':
                kind[i] = 1
            elif name in parts or name in ('source_cart', 'target_cart'):
                kind[i] = 2
            else:
                parent = model.body_parentid[i]
                kind[i] = kind[parent]
                roots[i] = roots[parent]
        self._kind = kind[model.geom_bodyid]
        self._links = [names[i] for i in model.geom_bodyid]
        self._targets = [roots[i] for i in model.geom_bodyid]
        self._first = None
        self._steps = 0
        self._touched_links = set()
        self._touched_targets = set()

    @property
    def clean(self):
        return self._first is None

    @staticmethod
    def opposed(digits):
        """Both sides must contact the selected part in the same physics step."""
        return not _THUMB.isdisjoint(digits) and not _FINGERS.isdisjoint(digits)

    def observe(self, geom_pairs, k):
        """Call once per physics step, including approach and settling."""
        if not len(geom_pairs):
            return
        tags = self._kind[geom_pairs]
        hit = (tags[:, 0] | tags[:, 1]) == 3
        if not hit.any():
            return
        if self._first is None:
            self._first = int(k)
        self._steps += 1
        for left, target in geom_pairs[hit]:
            if self._kind[left] != 1:
                left, target = target, left
            self._touched_links.add(self._links[left])
            self._touched_targets.add(self._targets[target])

    def report(self):
        return dict(right_only_clean=self.clean, left_contact_steps=self._steps,
                    first_left_contact_step=self._first,
                    left_contact_links=sorted(self._touched_links),
                    left_contact_targets=sorted(self._touched_targets))
