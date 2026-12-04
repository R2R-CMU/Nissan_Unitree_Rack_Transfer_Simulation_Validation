# Independent review of `stock-boundinsert-eu` (received 2026-12-01 17:36 EST, after registration and launch)

The candidate tree is unchanged by this review; the run continues as registered. Findings to read the result with:

1. **Suspected — hand swept while backing out after the new give-up.** Backing out of a pocket counts as walking, so
   the waist is straightened within about 0.7 s while the arm joints are held with no re-solve. The waist during
   insertion is about 0.60 / 0.24 / 0.41 rad (yaw / roll / pitch), so the hand and part move sideways inside the
   pocket. The rule is inherited from the control, but giving up during insertion was rare there (about 5 cases) and
   is the normal path in the candidate.
2. **Suspected, one case — straightening the torso during a localization hold entered with the hand in a pocket.** In
   one development order the body turned 10–18° around the stuck hand and the pelvis moved 0.14 m in 1 s.
3. **Confirmed cost — the 7 s limit cuts off some real placements.** In 323 archived shipment runs, 5 of 536 inserts
   that ended placed unaided took longer than 7 s (8.1–23.0 s; cells D12 twice, D02, D04, D05); 5 of 50 slow inserts
   succeeded overall, 0 of 6 in the control cohort's runs. D04 is the last part of an order and cannot be skipped,
   so a slow insert there now ends the order with this reason.

Verified without finding: no acceptance check, localization bound or scorer line changed; a part given up is never
counted as placed unaided; the new reason cannot crash scoring, labels or films; replay parity holds.

Planned for the successor cohort regardless of this result: keep the waist where it is while the hand is in a
pocket (during the back-out and during a hold entered from a pocket phase).
