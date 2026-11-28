set -eu
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=.:/tmp MUJOCO_GL=egl
base="$HOME/.local/share/reel-to-real"
for seed in 1059548187 1939906775;do
 for mode in changed original;do
  proj=onboard-frozen-hatch-pinch-ai
  if [ "$mode" = original ];then proj=onboard-frozen-top-combined-ag;fi
  cd "$base/$proj"
  dir="sim_kitting/fullstack/results/onboard/top-combined-ag-$seed-head-rgbd-s03"
  flock "$HOME/.cache/reel-to-real/onboard-gpu/3" venv/bin/python -u /tmp/r2r-hatch-pinch-pair.py "$dir" "/tmp/r2r-hatch-pinch-$mode-$seed.json" --order 0 --warp
 done
done
