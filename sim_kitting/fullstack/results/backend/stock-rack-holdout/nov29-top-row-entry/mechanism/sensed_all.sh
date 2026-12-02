#!/bin/bash
R=/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard
O=/home/r2r/.local/state/r2r-claude-lead/diag/sensed
for co in upright4-es upright3-er boundinsert-eu; do
  T=/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-$co
  for d in $R/stock-$co-[0-9]*-head-wrist-rgbd-shipment; do
    [ -f $d/sensor-replay.json ] || continue; [ -f $O/$(basename $d).json ] && continue
    echo "$T $d"
  done
done | xargs -P 4 -L 1 bash -c 'cd $0 && PYTHONPATH=$0:/home/r2r/.local/state/r2r-claude-lead/diag MUJOCO_GL=egl OMP_NUM_THREADS=2 CUDA_VISIBLE_DEVICES= nice venv/bin/python /home/r2r/.local/state/r2r-claude-lead/diag/sensedrelease.py $1 '$O' 2>&1 | tail -1'
