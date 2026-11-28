#!/usr/bin/env bash
set -eu
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
base="$HOME/.local/share/reel-to-real"
cohort=top-row-l-control
seed=1939906775
trial="$cohort-$seed-head-rgb-s03"
cd "$base/onboard-frozen-l-clear"
venv/bin/python - "$cohort" <<'PY'
import json,sys
from sim_kitting.fullstack.onboard_trials import HERE,fingerprints
from sim_kitting.fullstack.onboard_campaign import frozen_revision
audit=json.loads((HERE/'results/onboard-audit.json').read_text())
assert audit['passed'] and audit['source_hashes']==fingerprints()
assert audit['policy_options']['hatch_flange_clearance']
frozen_revision(HERE/'results/onboard',sys.argv[1])
PY
root=sim_kitting/fullstack/results/onboard
if ! test -s "$root/$trial/onboard-score.json"; then
    flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials \
        "$root/$trial" --seed "$seed" --profile head-rgb --source 3 --cohort "$cohort"
fi
cd "$base/onboard-replay-l-1502"
venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$root/$trial"
cd "$base/latency-g7xzu7oS"
venv/bin/python -u -m sim_kitting.fullstack.onboard_movies "$root" --cohort "$cohort" --expected 1 \
    --blender "$HOME/.local/share/r2r-blender-4.5/bin/python"
