set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
suite="$HOME/.local/share/reel-to-real/onboard-frozen-stock-supports-aw"
base="$HOME/.local/share/reel-to-real/onboard-frozen-stock-pilot-am"
slot="$HOME/.cache/reel-to-real/onboard-gpu/2"
idle() { while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r _; do sleep 3; done; }
cd "$suite"
out=sim_kitting/fullstack/results/onboard
idle
nice -n 10 flock "$slot" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for source in 2 4; do
 case "$source" in 2) seed=2946971498;;4) seed=2105861093;; esac
 tag=$(printf 's%02d' "$source")
 trial="$out/stock-supports-aw-$seed-head-rgbd-$tag"
 if [ ! -s "$trial/onboard-score.json" ];then
   idle
   nice -n 10 flock "$slot" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$trial" --profile head-rgbd --seed "$seed" --source "$source" --cohort stock-supports-aw
 fi
 nice -n 10 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$trial" > "$trial/independent-replay.log" 2>&1 &
done
wait
