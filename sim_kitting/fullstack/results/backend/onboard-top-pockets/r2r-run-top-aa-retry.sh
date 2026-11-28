set -eu
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-look-aa-r1"
lease="$HOME/.cache/reel-to-real/onboard-gpu/2";out=sim_kitting/fullstack/results/onboard
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for arg in 4187464910:head-rgbd 4187464910:head-wrist-rgbd 2544821232:head-rgbd;do
 seed=${arg%:*};profile=${arg#*:};f="$out/top-look-aa-$seed-$profile-s02"
 flock "$lease" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$f" --seed "$seed" --source 2 --profile "$profile" --cohort top-look-aa
 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$f"
done
