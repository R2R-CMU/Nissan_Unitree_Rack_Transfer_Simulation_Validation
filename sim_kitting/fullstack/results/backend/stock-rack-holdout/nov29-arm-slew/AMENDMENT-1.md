# Amendment 1 — candidate arm stopped early for cause (2026-11-29 21:25 EST)

The `stock-armrate-bs` arm was stopped after 8 of its 30 registered cases. Reason: an independent code review and a
CPU replay of the first candidate runs showed that the joint-space slew bound does not stop the arm IK from
requesting multi-radian reconfigurations; it stretches each one over seconds and holds the commanded hand up to
~25 cm off the planned path during extraction (limiter saturated on 43–50 % of ticks). The interim physical
outcomes at the stop were candidate 0/8 seated, 5 drops; control 2/7 seated, 3 drops. All 8 candidate runs remain
in the record and are reported. No candidate case was rerun or excluded.

The control arm (`stock-noparttag-bb`) continues on all 30 registered seeds. `nov29-whole-body-reach` reuses those
control runs as its control arm; that protocol was registered before any trial of its candidate.
