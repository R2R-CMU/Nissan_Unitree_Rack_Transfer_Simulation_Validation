#!/bin/bash
# go.sh <cohort-short> <seed> <source> <lease>
C=$1; S=$2; K=$3; L=$4; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$C
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-$C-bdpilot-s$K-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && exit 0
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-$C-bdpilot
