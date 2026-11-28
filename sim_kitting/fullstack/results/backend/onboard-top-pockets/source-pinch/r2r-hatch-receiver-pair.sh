set -eu
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=.:/tmp MUJOCO_GL=egl
for variant in original modified;do
 proj=onboard-frozen-hatch-original-ak
 if [ "$variant" = modified ];then proj=onboard-frozen-hatch-withdraw-aj;fi
 cd "$HOME/.local/share/reel-to-real/$proj"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u /tmp/r2r-hatch-receiver-pair.py sim_kitting/fullstack/results/onboard/hatch-withdraw-aj-1059548187-head-rgbd-s03 "/tmp/r2r-hatch-dest-match-$variant.json" --order 0 --warp
 venv/bin/python /tmp/r2r-score-hatch-receiver-pair.py "/tmp/r2r-hatch-dest-match-$variant"
done
