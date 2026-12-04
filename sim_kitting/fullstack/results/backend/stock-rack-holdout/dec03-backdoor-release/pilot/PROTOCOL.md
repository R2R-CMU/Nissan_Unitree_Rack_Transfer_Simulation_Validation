# Pilot: flared back-door V guides (`stock-flarev-gn`) v adopted (`stock-posture3-gh`), single transfers
Written 2026-12-03 ~19:20 EST, before any pilot run.
- Change: fixture only (`onboard_fixture.flare_back_door_guides`): back-door pockets' two V plates rolled 0.62 rad
  instead of 0.37 with longer plates; same bottom edge (21 v 20 mm apart) and top height (63 mm); opening at the top
  106 v 67 mm. Controller unchanged.
- Runs: single-part lanes (`onboard_trials --source K`), profile head-wrist-rgbd, seeds 301-308, on the three worst
  back-door pairs S01->D01, S13->D03, S10->D05, plus S07->D02 (a pair that mostly seats) to check for harm. Both arms
  on every seed. GPU physics is not bit-reproducible, so each run is an independent trial.
- Primary: back doors seated unaided (scorer `accepted` without help) on the three worst pairs, 24 runs per arm.
- Decision (pilot, not a registered result): go on to a registered 15-part orders study only if the candidate seats
  at least 6 more of the 24 and S07->D02 is no worse by more than 1 of 8. Otherwise record and stop.
- Secondary: tilt and height at hand-open and at the end (scorer-side), final position error of seated doors
  (a wider V must not move where seated doors rest).
