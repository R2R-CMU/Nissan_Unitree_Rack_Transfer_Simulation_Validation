# Amendments and deviations (written after all 16 orders were complete; final 2026-12-03 17:05 EST)
1. "Back doors seated, of those released at the destination": the scorer's `physically_released` also counts parts set
   down away from the rack after the robot gave up. RESULT.md reports that registered count and also the count of back
   doors that reached the hand-open phase at the destination.
2. The estimate-error primary is reported on all positions with a logged hand-open, as registered. A first draft used
   only positions reaching hand-open in both arms; review pointed out that this selects on a post-treatment event and
   enlarged the back-door gain (all four candidate back doors it removed were beyond 8 mm). Those matched figures are
   kept as a labelled post-hoc secondary.
3. The registered "first tick of open" is measured at the first head-camera fix after hand-open (`fixq.py` logs only
   ticks with a camera frame); RESULT.md says so. Truth is taken at the nearest recorded sample (review; changes
   counts by at most one).
4. The family split is reported on positions attempted in both arms, as registered.
5. Not registered: sensor replays of the two candidate early endings with a logging hook (`mechanism/wander.py`).
6. The first draft's walk-off wording (cause excluded, "2 in 24", "five while handling a part") overstated the data
   and was corrected after review.
