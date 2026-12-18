# Proposal: held-out protocol for the wrist in-hand path with 4l (NOT REGISTERED)

Status: draft proposal, dev branch dev/inhand-wire. Nothing here is registered, and no held-out seed has been run. Simulation only; no hardware, no plant readiness claim.

## Blocker

Amendment 6 §3 still requires the corrected 4g calibration-validity check to be registered and passed before any calibrated estimate counts toward gate 1. That is the owner's 4g calibration-validity decision, still open. Until it is decided, this protocol cannot be registered, and no held-out result on the calibrated path can count.

## Scope

- Path: wrist camera, `--inhand-wrist`, per-shift calibration, `--inhand-select 4l`, unchanged 4f WindowFilter, `stick` profile (Amendment 6 §1).
- Slots S13, S19, S24 (docked, full stock, depth).
- Held-out seeds 611 to 615, one run per slot per seed (15 runs), calibration draws fresh and drawn before the first run and recorded.
- Seeds 611-615, the 5000-series and 900001+ are not used for development.

## Availability floor (proposed, to be set before registration)

- Per run: at least 90% of hold frames issued (dev 4l on 9 runs: 611 of 629 frames issued, 97%).
- Pooled over the 15 runs: at least 90% issued.
- Below the floor, report the result and do not read the accuracy criteria as a pass.

## Criteria (mirroring Amendment 6 §3)

1. Hold screen: at least 7 s without lost opposition, with issued wrist-relative drift within 5 mm and 3° of truth (evaluator-only check).
2. Before loaded walking: either drift from closure within 5 mm / 3°, or a held-pose re-estimate from permitted sensors within 5 mm / 3° of truth.
3. Zero issued estimates outside 5 mm / 3° on the held-out runs (evaluator-only truth). Raw out-of-gate counts are reported, not a pass condition.
4. Calibration: calibrated estimates count only after the 4g check passes (blocker above).
5. Exact replay: every held-out run replays through sensor_replay with 0 differing commands across all hold frames, with the recorded calibration and the recorded inhand_select.

## Reporting

- Availability per run and pooled, issued out-of-gate, raw refusals by reason, engine stops, drift handling, median and p95 estimate latency (evaluator-side wrapper, contention noted).
- Every failure is reported. No seed is re-run for a better outcome.
- Dev results (inhand_combined_dev_20261216.json) are not held-out evidence.

## Not decided here

- Final floor values, the exact 4g threshold, and whether 4l is adopted are for the registration step after the owner's decision.
