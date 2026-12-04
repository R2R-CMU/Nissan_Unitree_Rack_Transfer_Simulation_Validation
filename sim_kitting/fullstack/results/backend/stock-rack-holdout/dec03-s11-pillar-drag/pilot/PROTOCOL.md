# Pilot protocol: loaded source exit (`stock-srcexit-go`) v adopted (`stock-posture3-gh`), single transfers from S11

Written 2026-12-03 21:35 EST before any candidate run. Candidate qualified; independent review requested before runs.

- Runs: `--source 11` single transfers (pillar S11 -> D11), profile head-wrist-rgbd, seeds 411-422 (12) in BOTH
  arms (control cohort label stock-posture3-gh-s11lane, candidate stock-srcexit-go-s11lane). Seeds 401-408
  (control only, already run: 3 of 8 placed, 4 load_observation_missing, 1 sensor timeout) are the motivating
  sample and are NOT part of the pilot comparison.
- Primary readout (scorer-side, `mechanism/slip7.py` style): held-pillar rotation in the hand at carry end relative
  to the end of 'close', counted over 45 deg.
- Pass (go to a registered orders comparison) only if ALL hold:
  1. candidate over-45-deg count <= 2 of 12 AND at least 3 fewer than control;
  2. candidate placed (accepted, no help) >= control + 3;
  3. no candidate run stops in or because of the exit manoeuvre (no stop or timeout during the backing-out, no
     route/no-route stall, no fall in carry), and the exit is logged as completed in every candidate run that
     reached carry;
  4. median carry duration grows by at most 5 s.
- Otherwise: not adopted; write up as is. GPU physics is not bit-reproducible; seeds fix the scenario only.

## Amendment 1 (2026-12-03 21:46 EST, before any candidate run)
- `stock-srcexit-go` was REJECTED in independent review and never run: during its exit the onboard controller still
  used the destination heading with the supply-rack position (`compact_navigation.command` sets control_yaw_world
  before the exit branch), putting the held-part target 90 deg off and turning the speed damping sideways.
- The review also found that the onboard `_read_navigation_pose` override never resets the measured-velocity filter
  when the navigation frame changes (RackJob's own version does, physics.py ~279-285). At carry start the pose
  estimate jumps about 2 m between rack frames; recorded leg commands confirm damping spikes of up to 1.55 m/s
  forward and 4.9 m/s sideways (`mechanism/flip.txt`), with
  the command on its limits for 99-100% of the first 1.5 s of carry in every source column. This does not by itself
  show that the spike causes the S11 drag (clipping is universal).
- New candidate `stock-framereset-gp` (option frame_change_reset): reset previous_xy, filtered_v and
  velocity_integral on a change of (active station, frame heading). Single factor. Independent review requested
  before runs.
- Control arm on seeds 411-422 is already SEEN: 2 of 12 placed; held-pillar rotation at the last trace sample over
  45 deg in 10 of 12 (`mechanism/control-411-422-rotation.txt`, rows s11lane-411..422).
- Criteria 1, 2, 4 unchanged (against these control figures). Criterion 3 becomes: a frame_change_reset event is
  logged at carry start in every candidate run that reaches carry, and no stop type absent from the control appears.
- Added mechanistic readout (both arms, `depth.py`/`depth7.py` style): pelvis travel toward the supply rack and the
  pillar's deepest point into the rack during the first 6 s of carry. Pre-committed follow-up: if that travel is
  still about 0.07-0.17 m under gp, the next single factor is direction-preserving speed scaling on the loaded
  departure leg (review finding 4), not the exit manoeuvre.
- Before any orders comparison: guard lanes from a far source column (e.g. S15/S10), since the reset fires at every
  station change; in orders, early endings and walk-offs are an explicit readout.

## Amendment 2 (2026-12-03 21:47 EST, before any candidate run)
Review of gp: reset logic correct, no residual spike. Applied its two changes: the reset no longer zeroes
velocity_integral (a body-frame load trim integrated from the command, which the spike never entered; zeroing it
would remove the arm-load trim exactly at carry start and add a second variable), and the reset is keyed on the active
station only. Re-qualified. Pre-existing stale previous_xy after recovery phases (retry_backout, inspect_load) noted,
not changed.

## Amendment 3 (2026-12-03 22:09 EST, after gp failed; before any gq run)
gp failed (`RESULT-gp.md`). Pre-committed next single factor, forked from the adopted gh (not from gp):
`stock-uniformleg-gq`, option uniform_departure_speed: in the carry phase, heading to the destination, while the
pose estimate is short of y 1.10 (the corner behind the supply rack), the navigator scales its body x/y speed
together instead of clipping each axis. Same seeds 411-422 against the same control (already seen). Criteria 1, 2, 4
as registered; criterion 3: no stop type absent from the control. Mechanistic readout as Amendment 1; the result
is meaningful only if pelvis travel toward the rack falls (control median +98 mm).
Amendment 3a (22:12, before any gq run): review fixed an empty-min crash, and found the load trim and the
final per-axis clip in physics.py re-tilt part of the command; the same option now also scales the final planar
leg command as a whole (after trim and damping) on those ticks. Re-qualified.

## Amendment 4 (2026-12-03 22:18 EST; confirmation of gq on fresh seeds, before any of these runs)
- Fresh seeds 431-454 (24), both arms (gh control, gq candidate), interleaved in the same session on leases 0-3.
- Primary: held-pillar rotation > 45 deg at the last trace sample of carry (`trace7` style).
- Pass to guard lanes (all of): (1) candidate over-45 count <= 6 of 24 AND at least 6 fewer than control;
  (2) candidate placed unaided >= control + 6; (3) no candidate run stops or falls between the start of carry and
  y 1.10 (the departure where the option acts), and among candidate runs with rotation <= 45 deg the placed share is
  at least 50% (adopted-controller orders: 5 of 8 for part 7 after a surviving carry); (4) median carry duration at
  most +5 s.
- Next if passed: guard lanes from source columns other than S11 (the option acts on every loaded departure), then a
  registered orders comparison with early endings and walk-offs as an explicit readout. The frame reset (gp) is not
  combined with gq unless gq is confirmed alone.

## Amendment 5 (2026-12-03 22:34 EST; guard lanes, before any of these runs)
Confirmation passed (`confirm/RESULT.md`). The option acts on every loaded departure, so guard other sources:
sources 1, 5, 8, 12, 15 (all five rack columns, three rows), seeds 461-466 each, both arms interleaved (60 runs).
Pass to orders if ALL: (1) candidate placed unaided summed over the 30 >= control - 3; (2) no source where the
candidate places 3 or more fewer than control; (3) no candidate stop or fall during the departure (carry start
to y 1.10); (4) median carry duration at most +3 s. Rotation > 45 deg reported per source.

## Amendment 6 (2026-12-03 23:12 EST; new candidate `stock-pathleg-gr`, before any registered gr run)
- gq is not adopted (guard failed). Post hoc at S01 it reached the corner 2-13 cm out because scaling the whole
  command toward a far waypoint shrank the correction across the route about sixfold (`guard/RESULT.md`).
- gr (option path_departure_speed, forked from the adopted gh): same gate as gq (carry, heading to the destination,
  estimate short of y 1.10); the command is split along and across the current route segment (along speed
  limited to 0.29 m/s, correction back onto the segment norm-clamped to 0.15 m/s), then scaled as a whole to the
  body limits; the walker's final planar command is scaled as a whole on the same ticks (as gq). Two independent
  reviews; fixes applied (segment reset per part and per carry).
- Development runs, unregistered (`devgr/`, an earlier revision of gr without those fixes; single transfers,
  seeds 461-466 at S01 and 431-436 at S11): at S01 the corner is reached at x -0.42..-0.47 (control -0.39..-0.47)
  and the carry ends where the control's does; placed S01 3 of 6, S11 4 of 6. For reference, in the 16 adopted
  orders S01 is placed unaided 3 of 16, so the control's 6 of 6 in the guard lanes was well above its order rate.
- Registered test (both arms gh and gr, interleaved per seed, leases 0-3, fresh seeds):
  - S11: seeds 501-524. Pass if gr rotation > 45 deg (last carry sample, as `confirm/confirm.py`) <= 6 of 24 and
    at least 6 fewer than gh, AND placed unaided >= gh + 6.
  - Guard, one source per column: S01 (col 0), S12 (col 1), S08 (col 2), S04 (col 3), S15 (col 4), seeds 531-542
    (12 each). Pass if placed unaided summed over the 60 >= gh - 4, AND no source with gr <= gh - 5 of 12 (about
    2 sd of a paired difference at this size).
  - Both: no gr stop or fall during the departure (carry start to y 1.10); median carry duration at most +3 s (S11
    and pooled guard separately).
  - All must hold to go to a registered orders comparison. A failure is reported as such; no further amendment of
    gr on these seeds.
