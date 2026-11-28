set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real"
cd "$root/onboard-frozen-stock-release-ao"
out=sim_kitting/fullstack/results/onboard
lock="$HOME/.cache/reel-to-real/onboard-gpu/2"
idle() { while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r line;do sleep 5;done; }
while [ ! -s "$out/stock-footing-control-1497332747-head-rgbd-s03/sensor-replay.json" ];do sleep 3;done
idle
flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 1059548187 1497332747;do
 folder="$out/stock-release-ao-$seed-head-rgbd-s03"
 idle
 nice -n 8 flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$folder" --profile head-rgbd --seed "$seed" --source 3 --cohort stock-release-ao
 nice -n 8 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$folder"
done
