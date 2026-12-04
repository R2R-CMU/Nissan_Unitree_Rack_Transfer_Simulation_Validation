# Push-recovery pilot (disclosed development runs, 2026-12-03)
Single transfers S08 to D13 on the adopted controller (`stock-posture3-gh`), with a sideways force on the pelvis
applied by the simulator one second into the carry (`push_trial.py`; device-side `xfrc_applied`, never seen by the
controller except through its own sensors). Runs: `results/onboard/stock-posture3-gh-push<N>n[<s>s]-s8-<seed>-head-wrist-rgbd-lane`.
Purpose: a repeatable way to start the drift seen in walk-offs (which cannot be replayed: GPU physics is not
bit-reproducible), and the first documented perturbation test.

| push | runs | peak ground speed | under 0.15 m/s again after | displaced (6 s) | outcome |
|---|---|---|---|---|---|
| 80 N, 0.25 s | 1 | 0.88 m/s | 1.5 s | 1.09 m | recovered, part seated |
| 120 N, 0.25 s | 2 | 1.35-1.38 m/s | 1.6-1.8 s | 1.17-1.29 m | recovered, part seated (both) |
| 160 N, 0.25 s | 2 | 2.89 m/s (fall) | - | 1.25 m | 1 fell (IMU tilt limit), 1 recovered and seated |
| 200 N, 0.25 s | 2 | | | | 1 fell, 1 recovered and seated |
| 30 N, 3 s | 8 (seeds 104-111) | | | | 4 seated; 104 displaced 1.9 m and standing, signs lost; 107 backward runaway, signs lost; 108 insert not completed; 110 placement unverified |
| 50 N, 3 s | 2 | | | | 104 placement unverified; 105 fell (IMU tilt limit) |

A short shove either is braked within 2 s or knocks the robot over; it does not produce the slow multi-second drift of
a walk-off. Sustained pushes (30 and 50 N for 3 s, closer to a part dragging on the rack) are queued.

## Sustained push and the walk-back candidate
30 N held for 3 s from one second into the carry pushes the robot past the destination; the adopted controller
(`stock-posture3-gh`) lost the signs and ended the order (`head_localization_lost`) in seeds 104 and 107, as in the
recorded walk-offs, while its own position estimate was still sound.

Candidate `stock-return2-gm` (option `return_to_signs`): when lost while walking or carrying, once per part, retrace
the odometry path walked since the last sign fix (breadcrumbs every 0.1 m) at <=0.15 m/s, turn back to the heading at
that fix, and resume the interrupted step at the next fix (velocity filter restarted, hand blended into the carry pose
over 1 s); give up to the old hold after 15 s. Controller-side only (own odometry and sign fixes).
`stock-return-gl` was the first version; an independent review found a straight-line return that could cut a rack
post, a full-speed lurch on resume, no heading restore and a hand jump; it was superseded before its pilot (two stray
gl runs, seeds 106/107, both seated, are not part of any comparison).

Pilot: paired by seed (106-111), gh v gm, `paired.sh`. Pushed runs are not reproducible (GPU physics), so each seed is
an independent trial, not a replay; whether the signs are lost at all varies.

Second review of gm (fix before any adoption, in a new fork; none affects this pilot):
1. `physics.py` carry branch reads `self.clock`, which only the onboard controller has: with the option off, plain
   RackJob users (operator, qualify, batch and compact trials) would crash on the first carry tick.
2. Resuming `return_to_aisle` restarts its wrist blend from the stale placement orientation (recapture `egress_quat`).
3. Resuming `walk_to_source` from `reach_pre`, or `carry` from late `orient_payload`/`preinsert`, can step the hand
   or carry a rolled wrist (blend there too).
4. The waist torso scale and the gaze offset still unwind while the arm is frozen during the retrace (hold both).
Also: pop breadcrumbs at 0.08 m so a steady drift under load cannot stall the retrace.

## Pilot result (seeds 106-111, plus gh 104/105): walk-back not adopted
| | seated | lost the signs | other |
|---|---|---|---|
| gh (adopted) | 4 of 8 (105, 106, 109, 111) | 2 (104: displaced and stationary; 107: backward runaway) | 108 insert not completed, 110 placement unverified |
| gm (walk-back) | 5 of 6 (106, 107, 109, 110, 111) | 1 (108: retrace ran, robot fell after 8 s) | |
Whether the push leads to a loss varies run to run, so 5/6 v 4/8 says nothing about the change itself; the one
retrace that ran ended in a fall, worse than the standing stop.

Mechanism (`mechanism/stock-return2-gm-...-108-...json`, sensor replay with an estimate log; replay passes):
after the push the robot settled 0.5 m from the destination (20.6 s), then from about 21 s drifted **backwards**, 0.3-0.6 m/s for
about 4 s (signs in view, estimate within 0.12 m), about 1 m/s by 26.5 s and 2 m/s only near the end, while its leg command was saturated forward (0.30 m/s plus full turn rate; the logged command
includes the 0.77 x velocity damping, which saturates against the drift). Its own position estimate stayed within
0.12 m of the truth while signs were in view; once lost (29.4 s) dead reckoning fell behind the truth (0.2 m, then
4 m by 37.5 s). The retrace commanded 0.15 m/s toward its trail and had no effect on the runaway.
So the walk-off is a locomotion failure (the walker does not brake a backward runaway under a saturated opposing
command), not a localization one; retracing on odometry cannot help once it starts, because odometry fails with it.
The walk-back option stays in `stock-return2-gm` (not adopted); its review findings are listed above.

## Command breakdown and a direct probe (time-boxed; walk-off work parked here)
`mechanism/cmdlog.py` replays a run and logs, each tick, the leg command and its parts (velocity damping
-0.77 x filtered velocity, integral trim, implied request). Logs in `mechanism/cmd/` (gh-104, gh-107, gh-109, gm-108;
all replays pass). In both runaways (gh-107, gm-108) the same sequence:
1. Just after the push, the navigator recovering the overshoot asks for backward, full sideways and full turn at once
   during **carry** (the `calm_empty_walk` envelope, written for exactly this combination, covers only empty-handed
   walking).
2. The robot starts drifting backwards and sideways; the damping term then pins the leg command at the forward limit
   (0.30) with the turn at its limit (0.32) for several seconds while the backward speed grows (0.3 to 1.4 m/s).
   Damping is added after any envelope and clipped only at the outer limits.
gh-104 (signs lost) was not a runaway: displaced 1.9 m and standing.

Probe (`probe_trial.py`, `go3.sh`): the same command, (-0.2, -0.29, 0.23) for 1.5 s, imposed one second into the carry
(open aisle, near the source), then control returned. 8 seeds (201-208) on gh: **0 runaways** (peak 0.47-0.54 m/s,
7 seated, 1 placement unverified). So the command pattern alone, from a slow walk, does not start one; both runaways
began while already moving after an overshoot near the destination rack.

Status: runaways are too rare to A/B (2 in 26 provoked runs; 0 walk-offs in 16 orders of the adopted controller), so
no candidate is tested. Hypotheses for a later test, with an incidence of at least 50% needed first: apply the calm
envelope to the final leg command (after damping) in all walking phases, or cap the damping term's turn and planar
share. The push table above is the documented perturbation result for the adopted controller.
