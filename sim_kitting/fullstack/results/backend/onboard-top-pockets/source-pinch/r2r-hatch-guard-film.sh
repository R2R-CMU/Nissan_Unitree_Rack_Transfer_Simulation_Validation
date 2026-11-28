set -eu
cd "$HOME/.local/share/reel-to-real/onboard-lab-v1"
export PYTHONPATH=. OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
venv/bin/python -u -m sim_kitting.fullstack.onboard_movies sim_kitting/fullstack/results/onboard --cohort hatch-withdraw-aj --expected 3 --blender "$HOME/.local/share/r2r-blender-4.5/bin/python"
venv/bin/python -u -m sim_kitting.fullstack.onboard_movies sim_kitting/fullstack/results/onboard --cohort hatch-original-ak --expected 2 --blender "$HOME/.local/share/r2r-blender-4.5/bin/python"
