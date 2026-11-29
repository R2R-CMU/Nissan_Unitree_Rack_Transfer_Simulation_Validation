set -eu
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
root="$HOME/.local/share/reel-to-real"
cd "$root/onboard-frozen-extraction-be"
out=sim_kitting/fullstack/results/onboard
lock="$HOME/.cache/reel-to-real/onboard-gpu/2"
idle() {
    venv/bin/python -c 'from sim_kitting.fullstack.interactive_budget import live_orders_active; import time
while live_orders_active(): time.sleep(.5)'
}
idle
nice -n 12 flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
for seed in 351510092 3142304106; do
    folder="$out/extraction-be-$seed-head-rgbd-s01"
    idle
    nice -n 12 flock "$lock" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$folder" --profile head-rgbd --seed "$seed" --source 1 --cohort extraction-be
    nice -n 12 venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$folder"
done
idle
cd "$root/onboard-lab-v1"
blender="$HOME/.local/share/r2r-blender-4.5/bin/python"
nice -n 12 flock "$lock" "$blender" -u -m sim_kitting.fullstack.onboard_movies "$out" --cohort extraction-be --expected 2 --blender "$blender" --reuse-scene
