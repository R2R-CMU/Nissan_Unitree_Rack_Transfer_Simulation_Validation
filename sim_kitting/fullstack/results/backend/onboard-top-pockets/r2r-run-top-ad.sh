set -eu
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-receiver-ad"
export PYTHONPATH=. MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=sim_kitting/fullstack/results/onboard
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for row in 1059548187:head-rgb 1939906775:head-rgb 1939906775:head-rgbd;do
  seed=${row%:*};profile=${row#*:};f="$out/top-receiver-ad-$seed-$profile-s03"
  flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$f" --seed "$seed" --profile "$profile" --source 3 --cohort top-receiver-ad
  venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$f"
done
