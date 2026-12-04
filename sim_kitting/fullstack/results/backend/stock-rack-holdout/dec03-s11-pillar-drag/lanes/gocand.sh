#!/bin/bash
# Single transfers from source S11 (pillar -> D11) on the candidate stock-framereset-gp, to check whether the carry drag and
# in-hand slip seen in orders reproduce without rack fill. Usage: go.sh <lease> <seed>...
T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-framereset-gp
L=$1; shift
for S in "$@"; do
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-framereset-gp-s11lane-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source 11 --cohort stock-framereset-gp-s11lane > $out.log 2>&1
done
