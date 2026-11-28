set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real"
out="sim_kitting/fullstack/results/onboard"
cd "$root/onboard-frozen-hatch-pinch-ai"
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 1059548187 3031396671 1939906775; do
 path="$out/hatch-pinch-ai-$seed-head-rgbd-s03"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$path" --profile head-rgbd --seed "$seed" --source 3 --cohort hatch-pinch-ai
 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$path"
done
cd "$root/onboard-frozen-top-combined-ag"
seed=3031396671
path="$out/hatch-control-ag-$seed-head-rgbd-s03"
flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$path" --profile head-rgbd --seed "$seed" --source 3 --cohort hatch-control-ag
venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$path"
