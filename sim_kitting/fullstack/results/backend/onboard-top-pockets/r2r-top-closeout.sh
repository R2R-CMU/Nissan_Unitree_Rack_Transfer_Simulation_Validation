set -eu
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-combined-ag"
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for n in 1 2;do
 f="/tmp/top-integrated-d03-$n.json"
 flock "$HOME/.cache/reel-to-real/onboard-gpu/2" venv/bin/python -u /tmp/r2r-top-closed-branch.py sim_kitting/fullstack/results/onboard/receiver-l-1059548187-head-rgb-s03 "$f" --order 0 --warp
 venv/bin/python /tmp/r2r-score-top-fixture.py "${f%.json}"
done
