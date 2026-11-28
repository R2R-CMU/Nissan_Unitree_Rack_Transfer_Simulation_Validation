set -euo pipefail
homebase="$HOME/.local/share/reel-to-real"
study="$homebase/onboard-frozen-lower-ar/sim_kitting/fullstack/results/backend/lower-target-80mm/no-guides-repeat"
stock="$homebase/onboard-frozen-stock-pilot-am"
station="$homebase/latency-g7xzu7oS"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=. MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
cd "$stock"
exec 9>"$HOME/.cache/reel-to-real/onboard-gpu/0"
flock 9
if [ ! -s "$study/repeat-score.json" ]; then
  venv/bin/python -u "$study/record_repeat.py" >"$study/physics.log" 2>&1
fi
cd "$station"
"$HOME/.local/share/r2r-blender-4.5/bin/python" -u -m sim_kitting.fullstack.blender_recording "$study/physical-record" --output-dir "$study/media" --prefix diagnostic --fps 25 --width 768 --height 432 --yield-to-live >"$study/blender.log" 2>&1
cd "$stock"
venv/bin/python "$study/check_support.py" >"$study/support.log"
python3 "$study/make_review.py" >"$study/review.log"
