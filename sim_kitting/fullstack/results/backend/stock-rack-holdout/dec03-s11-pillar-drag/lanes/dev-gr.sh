#!/bin/bash
# Development (unregistered) gr runs: -pilot- label. Usage: dev-gr.sh <lease> <source> <seed>...
L=$1; K=$2; shift 2; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-pathleg-gr
for S in "$@"; do
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-pathleg-gr-pilot-s$K-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-pathleg-gr-pilot > $out.log 2>&1
done
