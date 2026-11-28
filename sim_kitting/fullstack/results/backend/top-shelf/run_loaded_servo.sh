#!/usr/bin/env bash
# Run from a checkout containing these candidate scripts on the team's 5090.
set -eu
export MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
scripts=$(cd "$(dirname "$0")" && pwd)
frozen=${R2R_TOP_POLICY_HOME:-"$HOME/.local/share/reel-to-real/onboard-frozen-top-y"}
archive=${R2R_TOP_ARCHIVE:-"$frozen/sim_kitting/fullstack/results/onboard/receiver-l-4187464910-head-rgb-s02"}
output=${1:-"$PWD/warp-part-servo.json"}
output_dir=$(cd "$(dirname "$output")" && pwd)
output="$output_dir/$(basename "$output")"
export PYTHONPATH="$frozen:$scripts"
cd "$frozen"
flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u \
  "$scripts/../onboard-top-pockets/replay_branch.py" "$archive" "$output" --order 0 --part-servo --warp
