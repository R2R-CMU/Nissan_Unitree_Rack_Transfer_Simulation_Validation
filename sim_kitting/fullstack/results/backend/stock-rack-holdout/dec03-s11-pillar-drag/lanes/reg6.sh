#!/bin/bash
# Amendment 6: interleave gh and gr per (source, seed). Usage: reg6.sh <lease> "<source> <seed>" ...
L=$1; shift
for pair in "$@"; do set -- $pair; K=$1; S=$2
 for C in posture3-gh pathleg-gr; do
  T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$C
  out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-$C-a6-s$K-$S-head-wrist-rgbd-lane
  [ -f $out/onboard-score.json ] && continue
  cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-$C-a6 > $out.log 2>&1
 done; done
