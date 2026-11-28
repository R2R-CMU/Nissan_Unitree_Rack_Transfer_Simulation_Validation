set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real"
out=sim_kitting/fullstack/results/onboard
lock="$HOME/.cache/reel-to-real/onboard-gpu/2"
while [ ! -f "$root/onboard-frozen-stock-pilot-am/sim_kitting/fullstack/onboard-settings.json" ]; do sleep 2;done
if [ ! -e "$root/onboard-frozen-source-footing-an" ]; then python3 /tmp/r2r-stage-footing-an.py;fi
idle() { while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r line; do sleep 5; done; }
cd "$root/onboard-frozen-source-footing-an"
idle
flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 1059548187 1497332747; do
 for edition in source-footing-an stock-pilot-am; do
  if [ "$edition" = stock-pilot-am ]; then cohort=stock-footing-control;else cohort=source-footing-an;fi
  cd "$root/onboard-frozen-$edition"
  while [ ! -s sim_kitting/fullstack/results/onboard-audit.json ];do sleep 2;done
  folder="$out/$cohort-$seed-head-rgbd-s03"
  if [ ! -s "$folder/onboard-score.json" ];then
   idle
   nice -n 8 flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$folder" --profile head-rgbd --seed "$seed" --source 3 --cohort "$cohort"
  fi
  nice -n 8 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$folder"
 done
done
