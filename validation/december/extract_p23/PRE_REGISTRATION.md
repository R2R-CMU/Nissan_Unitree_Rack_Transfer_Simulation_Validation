# insert_pull dev sweep: pre-registration (development; gate pending)
Written 2026-12-19 before any sweep run (smoke S01 seed 0 off/0.20 and one identity run already done; disclosed).
Code: dev/extract-p23 working tree on dd0ae279 + flag insert_pull (default off). Solver stick. Native. Docked, full stock.
Slots: S01, S07 (part2); S25, S28 (part3). Seeds: 0, 201, 202 (dev range; not 5000-5999, 611-615, 641-645, 7000+, 9000+).
Pull levels: off (0.085), 0.12, 0.16, 0.20, 0.25 (part2); off, 0.12, 0.16, 0.20 (part3, below the 0.244 m CoM crossing).
n = 3 x (5+5+4+4) = 54 runs (the smoke runs are reported separately, not counted).
Per-run "reached" rule (truth used for evaluation only): a candidate was planned, final_pull_mm >= 0.9 x requested,
final_touch true, right thumb + (index or middle) in contact_links, no fixture_hits, no left-arm contact, 0 solver warnings.
Otherwise classify: planner refusal (reason), short pull, grip loss (final_touch false), robot-rack contact.
Report per slot and level reached/n with Wilson 95%. This screen measures shelf-supported pull only; it does not test a hold.
