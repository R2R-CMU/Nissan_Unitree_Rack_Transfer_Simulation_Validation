#!/usr/bin/env bash
set -eu
export MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
work="$HOME/.local/share/reel-to-real/onboard-frozen-top-y"
branch="/tmp/r2r-top-stance-test"
archive="$work/sim_kitting/fullstack/results/onboard/receiver-l-4187464910-head-rgb-s02"
cd "$work"
export PYTHONPATH="$work:$branch"
flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u "$branch/replay_branch.py" "$archive" "$branch/warp-part-servo.json" --order 0 --part-servo --warp
