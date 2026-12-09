#!/bin/bash
# Mesh-copy pillar lanes (dev scaffolding: marks still on the part; NOT a result about mark-free perception).
# Same source/seeds as the adopted gh's s11 lanes (stock-posture3-gh-s11lane, seeds 401-412): question = does the
# exact mesh copy behave like the box pillar in the pipeline's MJWarp physics? Usage: run.sh <lease>
L=$1; T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-meshpillar-gz
for S in $(seq 401 412); do
out=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-meshpillar-gz-s11lane-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L nice -n 10 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source 11 --cohort stock-meshpillar-gz-s11lane > $out.log 2>&1
echo "$S rc=$?"
done; echo LANESDONE
