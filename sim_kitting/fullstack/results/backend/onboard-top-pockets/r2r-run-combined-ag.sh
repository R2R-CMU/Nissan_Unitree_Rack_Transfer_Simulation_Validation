set -eu
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-combined-ag"
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=sim_kitting/fullstack/results/onboard
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 1059548187 1939906775;do
 f="$out/top-combined-ag-$seed-head-rgbd-s03"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$f" --seed "$seed" --source 3 --profile head-rgbd --cohort top-combined-ag
 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$f"
done
