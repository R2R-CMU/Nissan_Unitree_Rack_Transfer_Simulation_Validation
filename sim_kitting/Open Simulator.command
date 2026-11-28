#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
if [ ! -x sim_kitting/.venv/bin/python ] || ! sim_kitting/.venv/bin/python -c 'import mujoco, cv2, numpy, PIL, imageio_ffmpeg' 2>/dev/null; then
  if command -v uv >/dev/null 2>&1; then
    [ -x sim_kitting/.venv/bin/python ] || uv venv --python 3.10 sim_kitting/.venv
    uv pip install --python sim_kitting/.venv/bin/python -r sim_kitting/requirements.txt
  else
    py=""
    for candidate in python3.12 python3.11 python3.10; do
      if command -v "$candidate" >/dev/null 2>&1; then py="$candidate"; break; fi
    done
    if [ -z "$py" ]; then
      echo 'Install Python 3.10–3.12 or uv, then open the simulator again.'
      exit 1
    fi
    [ -x sim_kitting/.venv/bin/python ] || "$py" -m venv sim_kitting/.venv
    sim_kitting/.venv/bin/python -m pip install -r sim_kitting/requirements.txt
  fi
fi
case " $* " in
  *" --workcell "*|*" --transport "*|*" --grasp-profile "*) ;;
  *) sim_kitting/.venv/bin/python -m sim_kitting.fullstack.bootstrap ;;
esac
exec sim_kitting/.venv/bin/python -m sim_kitting.launcher "$@"
