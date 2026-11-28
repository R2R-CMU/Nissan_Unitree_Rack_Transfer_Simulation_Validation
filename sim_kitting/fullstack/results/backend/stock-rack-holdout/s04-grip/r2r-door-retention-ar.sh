set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real"; out=sim_kitting/fullstack/results/onboard; lock="$HOME/.cache/reel-to-real/onboard-gpu/2"
idle() { while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r line;do sleep 5;done; }
cd "$root/onboard-frozen-door-retention-ar"
idle
flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for pair in door-retention-ar:2105861093 door-retention-ar:3729651088 stock-pilot-am:3729651088;do
 proj=${pair%:*};seed=${pair#*:};cohort=$proj
 if [ "$proj" = stock-pilot-am ];then cohort=stock-door-control;fi
 folder="$out/$cohort-$seed-head-rgbd-s04"
 cd "$root/onboard-frozen-$proj"
 idle
 nice -n 8 flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$folder" --profile head-rgbd --seed "$seed" --source 4 --cohort "$cohort"
 nice -n 8 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$folder"
done
