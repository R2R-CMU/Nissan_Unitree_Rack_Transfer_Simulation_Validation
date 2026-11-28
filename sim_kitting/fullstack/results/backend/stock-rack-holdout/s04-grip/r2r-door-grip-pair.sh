set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real";out=sim_kitting/fullstack/results/onboard;lock="$HOME/.cache/reel-to-real/onboard-gpu/2"
cd "$root/onboard-frozen-stock-pilot-am"
while [ ! -e "$out/stock-door-control-3729651088-head-rgbd-s04/sensor-replay.json" ];do sleep 3;done
for proj in stock-pilot-am door-retention-ar;do
 cd "$root/onboard-frozen-$proj"
 while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r line;do sleep 5;done
 nice -n 8 flock "$lock" venv/bin/python -u /tmp/r2r-door-grip-physical-pair.py "$out/stock-pilot-am-2105861093-head-rgbd-s04" "/tmp/r2r-door-grip-pair-$proj.json"
done
