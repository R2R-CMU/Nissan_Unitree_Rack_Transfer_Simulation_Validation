set -eu
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-y"
out=sim_kitting/fullstack/results/onboard
lease="$HOME/.cache/reel-to-real/onboard-gpu/1"
venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
venv/bin/python - <<'PY'
from sim_kitting.fullstack.onboard_campaign import frozen_revision
from sim_kitting.fullstack.onboard_trials import HERE
frozen_revision(HERE/'results/onboard','top-pocket-y')
PY
for mode in candidate base; do
 args=()
 if [ "$mode" = candidate ]; then args+=(--rack); fi
 f="/tmp/r2r-top-y-$mode-warp.json"
 if [ ! -f "$f" ]; then flock "$lease" venv/bin/python -u /tmp/r2r-top-pocket-branch.py "$out/receiver-l-1059548187-head-rgb-s03" "$f" --order 0 --warp "${args[@]}"; fi
done
for seed in 1059548187 1939906775; do
 d="$out/top-pocket-y-$seed-head-rgb-s03"
 if [ ! -f "$d/onboard-score.json" ]; then flock "$lease" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$d" --seed "$seed" --profile head-rgb --source 3 --cohort top-pocket-y; fi
 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$d"
done
