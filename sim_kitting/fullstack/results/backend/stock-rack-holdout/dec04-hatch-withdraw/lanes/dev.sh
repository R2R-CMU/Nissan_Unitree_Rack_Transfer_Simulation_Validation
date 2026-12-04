#!/bin/bash
# Development runs of the candidate (not part of any registered test). Usage: dev.sh <lease> <source:seed>...
L=$1; shift; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-openfollow-gs
for SS in "$@"; do K=${SS%%:*}; S=${SS##*:}
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-openfollow-gs-dev-s$K-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L nice -n 10 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-openfollow-gs-dev > $out.log 2>&1
done
