set -eu
cd "$HOME/.local/share/reel-to-real/onboard-frozen-top-look-hatch-af"
export PYTHONPATH=.:/tmp MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for choice in notch empty rails stationary;do
 f=/tmp/top-notch-d03-2;opt=(--motion)
 if [ "$choice" = empty ];then opt+=(--empty-control);fi
 if [ "$choice" = rails ];then f=/tmp/top-rails-d03-2;fi
 if [ "$choice" = stationary ];then opt=();fi
 flock "$HOME/.cache/reel-to-real/onboard-gpu/1" venv/bin/python -u /tmp/r2r-top-hatch-look.py "$f" /tmp/r2r-top-af-$choice.json --source 3 --fast "${opt[@]}"
done
