set -eu
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
cd "$HOME/.local/share/reel-to-real/onboard-frozen-wrist-paired-ab"
out=sim_kitting/fullstack/results/onboard
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
venv/bin/python - <<'PY'
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.onboard_campaign import frozen_revision
frozen_revision(HERE/'results/onboard','wrist-paired-ab')
PY
flock "$HOME/.cache/reel-to-real/onboard-gpu/2" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$out/wrist-paired-ab-4187464910-head-wrist-rgbd-s02" --profile head-wrist-rgbd --seed 4187464910 --source 2 --cohort wrist-paired-ab
