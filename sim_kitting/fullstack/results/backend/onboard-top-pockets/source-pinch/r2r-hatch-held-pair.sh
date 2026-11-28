set -eu
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=.:/tmp MUJOCO_GL=egl
base="$HOME/.local/share/reel-to-real"
for mode in changed original;do
 proj=onboard-frozen-hatch-withdraw-aj
 if [ "$mode" = original ];then proj=onboard-frozen-hatch-pinch-ai;fi
 cd "$base/$proj"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u /tmp/r2r-hatch-held-pair.py "sim_kitting/fullstack/results/onboard/hatch-pinch-ai-1059548187-head-rgbd-s03" "/tmp/r2r-hatch-held-$mode.json" --order 0 --warp
done
