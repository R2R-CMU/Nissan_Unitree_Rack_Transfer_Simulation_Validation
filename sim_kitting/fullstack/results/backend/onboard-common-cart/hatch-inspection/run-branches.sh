set -eu
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
base="$HOME/.local/share/reel-to-real"
root=sim_kitting/fullstack/results/onboard
for spec in 'v common-cart-v-901009688-head-rgbd-shipment 1 guard' 'v common-cart-v-901009688-head-rgbd-shipment 1 base' 'u common-cart-u-3039584005-head-rgbd-shipment 1 guard' 'l receiver-l-3171226975-head-rgbd-s09 0 guard' 'u common-cart-u-3039584005-head-rgbd-shipment 1 base' 'l receiver-l-3171226975-head-rgbd-s09 0 base'; do
 read -r source receipt n mode <<< "$spec"
 cd "$base/onboard-hatch-check-$source"
 dest="/tmp/r2r-hatch-check-$source-$mode-warp.json"
 args=()
 if [[ "$mode" = guard ]]; then args+=(--rack); fi
 if [[ ! -f "$dest" ]]; then
  flock "$HOME/.cache/reel-to-real/onboard-gpu/3" venv/bin/python -u /tmp/r2r-probe-hatch-check.py "$root/$receipt" "$dest" --order "$n" --warp "${args[@]}"
 fi
done
