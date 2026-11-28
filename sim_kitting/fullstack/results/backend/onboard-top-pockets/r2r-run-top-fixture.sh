set -eu
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-y"
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for mode in rails notch;do
 args=()
 if [ "$mode" = notch ];then args+=(--cutout);fi
 flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u /tmp/r2r-top-fixture-branch.py sim_kitting/fullstack/results/onboard/receiver-l-1059548187-head-rgb-s03 "/tmp/r2r-top-fixture-$mode.json" --order 0 --warp "${args[@]}"
done
