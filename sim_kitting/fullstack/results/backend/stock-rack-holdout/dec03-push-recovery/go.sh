#!/bin/bash
# go.sh <newton> <seed> [source]
F=$1; S=$2; K=${3:-8}; D=${4:-0.25}
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-push${F}n${D}s-s$K-$S-head-wrist-rgbd-lane
cd /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh && flock /home/r2r/.cache/reel-to-real/onboard-gpu/2 env PYTHONPATH=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B /home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-push-recovery/push_trial.py $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-posture3-gh-push --push-newton $F --push-seconds $D
