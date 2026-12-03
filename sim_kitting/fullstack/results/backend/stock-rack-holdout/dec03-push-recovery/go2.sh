#!/bin/bash
# go2.sh <cohort-short e.g. posture3-gh> <newton> <seconds> <seed> [source]
C=$1; F=$2; D=$3; S=$4; K=${5:-8}; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$C
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-$C-push${F}n${D}s-s$K-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && exit 0
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/2 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B /home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-push-recovery/push_trial.py $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-$C-push --push-newton $F --push-seconds $D
