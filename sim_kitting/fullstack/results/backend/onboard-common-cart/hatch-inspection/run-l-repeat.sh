set -eu
base="$HOME/.local/share/reel-to-real"
root=sim_kitting/fullstack/results/onboard
cd "$base/onboard-hatch-check-l"
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
while [ ! -f /tmp/r2r-hatch-check-l-base-warp.json ]; do
 if ! kill -0 1371235 2>/dev/null; then exit 1; fi
 sleep 10
done
for mode in base guard; do
 out="/tmp/r2r-hatch-check-l-repeat-$mode-warp.json"
 args=()
 if [ "$mode" = guard ]; then args+=(--rack); fi
 if [ ! -e "$out" ]; then
  flock "$HOME/.cache/reel-to-real/onboard-gpu/3" venv/bin/python -u /tmp/r2r-probe-hatch-check.py "$root/station-a6e289efb6514341b0db9bbeb37103c5" "$out" --order 0 --warp "${args[@]}"
 fi
done
