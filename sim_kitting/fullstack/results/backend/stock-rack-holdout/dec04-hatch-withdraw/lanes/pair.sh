#!/bin/bash
# Registered pilot (pilot/PROTOCOL.md): control then candidate per source:seed on one lease. Usage: pair.sh <lease> <source:seed>...
L=$1; shift; O=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard
for SS in "$@"; do K=${SS%%:*}; S=${SS##*:}
for arm in posture3-gh openfollow-gs; do T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$arm
out=$O/stock-$arm-ofpilot-s$K-$S-head-wrist-rgbd-lane
[ -f $out/onboard-score.json ] && continue
cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L nice -n 10 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $K --cohort stock-$arm-ofpilot > $out.log 2>&1
done; done
