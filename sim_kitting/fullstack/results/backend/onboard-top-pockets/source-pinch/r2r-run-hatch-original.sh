set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
cd "$HOME/.local/share/reel-to-real/onboard-frozen-hatch-original-ak"
out=sim_kitting/fullstack/results/onboard
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 1059548187 3031396671;do
 f="$out/hatch-original-ak-$seed-head-rgbd-s03"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$f" --profile head-rgbd --seed "$seed" --source 3 --cohort hatch-original-ak
 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$f"
done
