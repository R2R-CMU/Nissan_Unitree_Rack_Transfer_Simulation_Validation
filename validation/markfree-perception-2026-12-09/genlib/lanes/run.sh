#!/bin/bash
# Interleaved lane test: generated grasp entry (library_override) vs the shipped library on the same seeds.
# Arms: ctl = onboard-frozen-stock-genlib-ha (no override), gen = genlib-<fork>. Usage: run.sh <lease> <fork> <source> <seeds...>
L=$1; FORK=$2; SRCSLOT=$3; shift 3
R=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard
for S in "$@"; do
 for ARM in ctl gen; do
  if [ $ARM = ctl ]; then T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-genlib-ha; C=stock-genlib-ha-s${SRCSLOT}lane
  else T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-genlib-$FORK; C=stock-genlib-$FORK-s${SRCSLOT}lane; fi
  out=$R/$C-$S-head-wrist-rgbd-lane
  [ -f $out/onboard-score.json ] && continue
  cd $T && flock /home/r2r/.cache/reel-to-real/onboard-gpu/$L nice -n 10 env PYTHONPATH=$T MUJOCO_GL=egl OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 venv/bin/python -B -m sim_kitting.fullstack.onboard_trials $out --profile head-wrist-rgbd --seed $S --source $SRCSLOT --cohort $C > $out.log 2>&1
  echo "$ARM $S rc=$?"
 done
done; echo LANESDONE
