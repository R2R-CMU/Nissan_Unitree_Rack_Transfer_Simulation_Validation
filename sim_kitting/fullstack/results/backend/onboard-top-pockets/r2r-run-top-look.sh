set -eu
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-y"
lease="$HOME/.cache/reel-to-real/onboard-gpu/1"
flock "$lease" venv/bin/python -u /tmp/r2r-top-angle-branch.py sim_kitting/fullstack/results/onboard/receiver-l-1059548187-head-rgb-s03 /tmp/r2r-top-y-angle-warp.json --order 0 --warp --rack >/tmp/r2r-top-angle.log 2>&1 || cat /tmp/r2r-top-angle.log
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-look-z"
for mode in base look empty; do
  extra=()
  if [ "$mode" != base ];then extra+=(--motion); fi
  if [ "$mode" = empty ];then extra+=(--empty-control); fi
  flock "$lease" venv/bin/python -u /tmp/r2r-check-top-look.py sim_kitting/fullstack/results/onboard/inspection-d-4187464910-head-wrist-rgbd-s02 /tmp/r2r-top-z-$mode.json "${extra[@]}"
done
