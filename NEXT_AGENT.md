# Nissan trim transfer on the RTX 5090

## Start here

Read `/home/r2r/nissan_workcell_2026-12-13/CHANGES.md` first, then `AGENT_PROMPT.md` in that directory, this continuation, and `validation/december/README.md`. Read the actual input documents as directed in the assignment. Preserve the release byte for byte. Recheck the current checkout, services, active runs and results. Do not assume this handoff is newer than a teammate's work.

**Scope is simulation only.** Never connect to a robot, publish motor commands, authorize a lab trial or make a plant readiness claim. The handoff decision is **no go for hardware**.

The owner superseded only two restrictions from the original instructions. The current working branch is `main`. Commit and push verified changes to the existing team GitHub repository as BillyChern at meaningful checkpoints and about every 30 minutes during active development. The owner also authorized the simulation at the team's original port 8770 to advance to tested builds. Stage and verify before a switch. Do not start scheduled jobs, rewrite history or discard a colleague's work. Keep all scans, supplier documents, videos, customer geometry, trajectory data, raw logs, private weights and authentication material off public GitHub. Preserve the complete evidence tree on the workstation and push the sanitized per-run outcome and checksums for each run, including failures. Do not run a blind recursive git add.

## Locate and verify

```bash
cd /home/r2r/nissan-dec-main
export TRIM_ROOT=/home/r2r/nissan_workcell_2026-12-13
export TRIM_RUNS=/home/r2r/nissan-dec-runs
export TRIM_MODELS=/home/r2r/nissan-8770-backup-20261213/weights
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
P=/home/r2r/nissan-dec-runtime/bin/python
git status --short --branch
git remote -v
git fetch origin
git log -4 --oneline
git rev-list --left-right --count HEAD...origin/main
git config user.name
gh api user --jq .login
systemctl --user show nissan-dec-station r2r-factory-watch nissan-trim-review -p ActiveState -p WorkingDirectory
readlink -f /home/r2r/nissan-dec-serving
cat /home/r2r/nissan-dec-serving/revision
nvidia-smi
df -h /home
"$P" -m trimstack.job
(cd "$TRIM_ROOT" && sha256sum --quiet -c SHA256SUMS)
```

Use the actual tailnet address from `tailscale ip -4` or the station environment. Check /health, /whole-body, /catalog, /state, /results, and active user sessions before touching a service. Never print credentials. The existing release branch `release/8770-2026-12-13` at `da8a63828b4267595ad23e48f57b7fb50a2e9663` reconstructs the previous two source trees. Keep that branch frozen. The original source trees and records are also intact on disk. The old unit is `r2r-factory-watch.service` with a reversible port-only override to 8771. The geometry review on 8786 is independent. Leave both alone. The current simulation is `nissan-dec-station.service` on 8770. Its initial deployed build is `2383cc96ece7be4b48bed08ea9c9e3ca8b7d312a`. The checkout may have newer evidence or fixes. Never edit a served build in place.

## Reproduce the actual baseline

The code already contains a free G1, a right Dex3-1 grasp generator, head-based registration, a physical pick sequence, a restricted SONIC approach, contact and displacement scoring, and a two-tab station. Preserve proven behavior while closing failures. Do not return to the 15-cell proxy. Use `scene.json` and the 30 source and 18 destination openings. No markers or artificial grip features on any part. Keep the rack unmarked unless a controlled experiment justifies a change. The current head camera is simulated and uncalibrated. Depth is required by the current geometric estimator. The RGB-only fallback rejects unsupported estimates. It is not a competitive monocular baseline.

Inspect the live run `cell-20261214T002312-c5cef1` and command-line run `walk13e`. Their control and trajectory files matched. They are one repeated nominal condition, never independent successes. The 65 mm brake setting, planted-foot alignment and downward wrist turn are intentional. The 50 mm brake trial `walk13d` had shelf contact and missed the grasp. The new program ends at the source. Carry, placement and return have never qualified.

```bash
"$P" -m trimstack.sensor_replay walk13e
"$P" -m trimstack.grasp_tests /home/r2r/dec_grasp_dev/repro_01 /home/r2r/dec_grasp_dev/pinch_01
"$P" -m trimstack.check_archive validation/december/development.json "/tmp/r2r-check-$(date +%s).json"
```

The replay test requires matching code hashes. Use the matching immutable build when HEAD advances. Use a separate run directory with copies of the exact active libraries for all new development. Do not replace the live banks. The early libraries, B banks and active banks are distinct. Inspect each trial's `library.json` and `config.json`. Store a separate study plan before running.

```bash
LIVE=$TRIM_RUNS
export TRIM_RUNS=$(mktemp -d /home/r2r/nissan-dev-XXXXXXXX)
cp -a "$LIVE/libraries" "$TRIM_RUNS/libraries"
"$P" -m trimstack.engine --slot S13 --stock --walk --id check-01
"$P" -m trimstack.record --blend check-01
"$P" -m trimstack.matrix compare-01 paired
"$P" -m trimstack.matrix nominal-01 stock --jobs 3
"$P" -m trimstack.matrix shifted-01 shift --jobs 3
"$P" -m trimstack.record
```

Use unique IDs for every attempt. Run GPU comparisons sequentially and log contention. Never overwrite, delete, backdate or silently skip a failed trial. Inspect the engine's timing and timestep, backend, warnings, contact and constraint capacity. Dynamic programs may fail with zero subprocess exit status. Read the audit. Use the guide in `validation/december/grasps/README.md` to regenerate the libraries and add new unseen parts with the same ingestion interface. The pillar needs the inverse-section fallback. Do not hard-code a winning grasp ID or use a holdout for tuning.

## Work through these gates in order

1. **Fix retention before attempting a loaded walk.** Inspect S13–S24 in holdD and both loss cases in shiftD. Turning a short trim downward preserved contact for seven seconds in all 12 nominal starts. It shifted roughly 20–26 mm and 7–8° during that hold. No trial passed the drift screen. The measured seven-second interval excludes the motion into the hanging pose. Track the whole motion from grip closure as well. Review the raw slip curves in `/home/r2r/dec_motion_dev/dec_evidence/motion/`. Compute a stable wrist-relative pose from real sensor channels using visible surfaces and encoder kinematics. Treat occlusion, estimator disagreement or unobservable motion as a stop. Test a different opposing finger pair, a grasp nearer the center of mass, or a supported regrasp while the part is still on the shelf. Reject reconstructed clip surfaces and contact proxies that disagree with the scanned skin. Use actual joint and actuator limits. Do not increase friction, weld a part, prescribe a root transform, or inject a desired object motion.
2. **Solve the long trim and pillar cover.** The deployed station only pulls these a short distance before stopping. The long part is still mostly inside the rack. Full-pull experiments lost support or failed to engage. For each case, inspect raw solver evidence under `/home/r2r/dec_motion_dev/dec_motion_dev/` and fixture results under `/home/r2r/dec_grasp_dev/`. Test a configuration that reduces the gravity moment as the rear clears. If the right hand alone cannot produce the required wrench within limits, quantify that limitation before proposing any hardware change. Never invent a fixture or shrink the stock. Check the measured geometry of the opposite short trim before enabling paired placement.
3. **Make observation and docking reusable.** The current walk entry point accepts only S13. Generalize localization to both racks using onboard signals. Test recovery at S27 and S30 where previous views were rejected. Reobserve before contact and verify clearance and neighbors after withdrawal. Distinguish failed vision, wrong opening, infeasible wrist, posture, slip and unsupported part. Do not use ground truth, simulator IDs or hidden random seeds in policy code. Keep the sensor replay and stale-frame tests green. Only add a sensor or rack tag after a controlled comparison.
4. **Test loaded motion in simulation only after the grip is stable.** The provisional engineering screen requires at least seven seconds without lost opposition, no fixture contact, over 10 mm clearance, over 50 mm floor margin and at most 5 mm and 3° drift. These are internal diagnostics. Tighten them to actual insertion tolerance if needed. Make the runtime transition from measured sensors independently of the truth evaluator. Check load, balance, self-collision, grip drift, braking, turning and the full swept shape. Side-stepping failed the earlier unloaded gait test. Do not assume it works. Never reset the robot or part between phases.
5. **Complete insertion, inspection and return.** Observe destination occupancy and orientation again. Enforce real kit capacity and next-open row order, validate the rear and neighbor clearance, remove contact under control and check release. Return to the start. Preserve every retry and keep the same clock. Human review must cover correct slot, orientation, accessible end without overhang and retention while the rack moves. Keep the fixed released rack unchanged and design a separate measured moving-rack test. No mock signatures or automatic approvals.
6. **Run the complete validation plan from AGENT_PROMPT.md and KPI.md.** Reserve new CAD holdouts and blind seeds before tuning. Report nominal, perturbed and unseen outcomes separately. Include sufficient trials per family and condition, confidence intervals with assumptions, every failure, interventions, actual median and p95 cycle time from Start through return, and native versus Warp differences. At least 100 per condition is the stated evidence goal once integrated. No reclassification of development probes. Use the exact official v2 scorer and the same plant footage for both methods. No edge or extra-demonstration claim without the specified tests.
7. **Ship only tested simulation changes.** Verify browser start, pause, resume, stop, history search, camera switching, full-length films, Blender versus recorded state and clear failure reporting. Preserve all previous builds, libraries, service definitions and recordings. Use a fresh staging port with separate output. Freeze a committed revision with `bash trimstack/freeze.sh HEAD`. Validate the staged process from that immutable directory with the matching TRIM_REVISION. Check the live job and any active encoding first. When idle, switch the serving symlink and the matching revision environment together, restart only nissan-dec-station, then verify health, the operator and developer tabs, recording ranges, previous station and review URLs. Roll back both the environment and symlink on any failure. Never change the live service for an untested experiment.
8. **Keep the team informed.** At each checkpoint, inspect the diff, tests, sensitive-data boundary, author and remote. Push clean source, tests, documentation and sanitized numerical evidence to origin/main. Fetch and reconcile other contributors' work normally. No force push. Explicitly report the served commit separately from the latest Git commit, new evidence paths, worst cases, blockers and what physical deployment would still require. If a gate fails, preserve that exact failure, investigate alternatives and report a no-go. Never claim the full rack-to-rack job or all KPIs have succeeded on the basis of a pickup.
