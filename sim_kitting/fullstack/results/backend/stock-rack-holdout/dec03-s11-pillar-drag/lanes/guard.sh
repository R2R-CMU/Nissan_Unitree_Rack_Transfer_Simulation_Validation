#!/bin/bash
# Amendment 5 guard lanes: interleave gh and gq per (source, seed). Usage: guard.sh <lease> <source> <seed>...
L=$1; K=$2; shift 2
for S in "$@"; do for C in posture3-gh uniformleg-gq; do
  T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$C
  out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-$C-guard-s$K-$S-head-wrist-rgbd-lane
  [ -f $out/onboard-score.json ] && continue
  cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-$C-guard > $out.log 2>&1
done; done
