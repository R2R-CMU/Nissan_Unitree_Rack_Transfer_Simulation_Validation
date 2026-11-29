set -eu
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
study="$(cd "$(dirname "$0")" && pwd)"
for branch in stock-tags94-ba grip-loss-bf; do
    cd "$HOME/.local/share/reel-to-real/onboard-frozen-$branch"
    export PYTHONPATH="$PWD"
    venv/bin/python -c 'import time
from sim_kitting.fullstack.interactive_budget import live_orders_active
while live_orders_active():time.sleep(.5)'
    flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python "$study/restore.py" "$branch" "$study/restored-$branch.json"
done
