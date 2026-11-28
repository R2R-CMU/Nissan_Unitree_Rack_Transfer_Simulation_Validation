set -eu
root="$HOME/.local/share/reel-to-real/onboard-lab-v1";cd "$root"
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
blender="$HOME/.local/share/r2r-blender-4.5/bin/python"
for spec in door-retention-ar:2 stock-door-control:1; do
 while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2 | read -r line;do sleep 5;done
 nice -n 12 "$blender" -u -m sim_kitting.fullstack.onboard_movies sim_kitting/fullstack/results/onboard --cohort "${spec%:*}" --expected "${spec#*:}" --blender "$blender" --reuse-scene
done
