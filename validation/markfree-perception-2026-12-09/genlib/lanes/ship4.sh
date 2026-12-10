#!/bin/bash
# Full 15-order shipments, generated-entry library (genlib-lib1-hi) vs shipped (genlib-ha), interleaved, same seed.
# Usage: ship4.sh <lease> <arm1,arm2,...> <seed...> (arms = genlib fork suffixes, run in order per seed)
L=$1; ARMS=$2; shift 2
R=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard
for S in "$@"; do for ARM in ${ARMS//,/ }; do
  T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-genlib-$ARM; C=stock-genlib-$ARM-ship
  out=$R/$C-$S-head-wrist-rgbd-shipment; [ -f $out/onboard-score.json ] && continue
  cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L nice -n 10 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --cohort $C > $out.log 2>&1
  echo "$ARM $S rc=$?"
done; done; echo SHIPDONE
