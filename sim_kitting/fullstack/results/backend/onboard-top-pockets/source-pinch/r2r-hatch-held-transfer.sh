set -eu
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=.:/tmp MUJOCO_GL=egl
cd "$HOME/.local/share/reel-to-real/onboard-frozen-hatch-withdraw-aj"
while [ ! -f /tmp/r2r-hatch-held-original.json ];do sleep 5;done
flock "$HOME/.cache/reel-to-real/onboard-gpu/0" venv/bin/python -u /tmp/r2r-hatch-held-transfer.py sim_kitting/fullstack/results/onboard/hatch-pinch-ai-1059548187-head-rgbd-s03 /tmp/r2r-hatch-held-through-destination.json --order 0 --warp
venv/bin/python /tmp/r2r-score-held-transfer.py /tmp/r2r-hatch-held-through-destination
