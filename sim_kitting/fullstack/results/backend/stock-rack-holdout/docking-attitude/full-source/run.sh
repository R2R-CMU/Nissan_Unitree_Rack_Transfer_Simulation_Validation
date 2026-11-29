set -eu
study=$(CDPATH= cd "$(dirname "$0")" && pwd)
cd "$HOME/.local/share/reel-to-real/onboard-frozen-stock-head-tilt-ax"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=. MUJOCO_GL=egl
slot="$HOME/.cache/reel-to-real/onboard-gpu/2"
idle() {
  while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r _ || python3 -c 'import json;exit(json.load(open("sim_kitting/fullstack/results/onboard/.station.json"))["status"] not in ("queued","running","rendering"))'; do sleep 3; done
}
idle
if [ ! -s sim_kitting/fullstack/results/onboard-audit.json ]; then
  nice -n 12 flock "$slot" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
fi
venv/bin/python -c "from sim_kitting.fullstack.onboard_trials import HERE; from sim_kitting.fullstack.onboard_campaign import frozen_revision; frozen_revision(HERE/'results/onboard','stock-head-tilt-ax')"
for seed in 2946971498 3039155846; do
  trial="sim_kitting/fullstack/results/onboard/stock-head-tilt-ax-$seed-head-rgbd-s02"
  if [ ! -e "$trial/onboard-score.json" ]; then
    idle
    nice -n 12 flock "$slot" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$trial" --seed "$seed" --source 2 --profile head-rgbd --cohort stock-head-tilt-ax
  fi
done
