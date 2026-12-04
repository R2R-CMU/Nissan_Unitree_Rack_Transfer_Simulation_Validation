#!/bin/bash
# Diagnostic (not a candidate test): adopted gh only, S11, old v new seed sets interleaved. Usage: diag.sh <lease> <seed>...
L=$1; shift; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh
for S in "$@"; do
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-diag-s11-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source 11 --cohort stock-posture3-gh-diag > $out.log 2>&1
done
