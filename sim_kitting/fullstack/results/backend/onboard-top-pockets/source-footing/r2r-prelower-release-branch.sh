set -eu
root="$HOME/.local/share/reel-to-real"
out=sim_kitting/fullstack/results/onboard
export PYTHONPATH=. MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$root/onboard-frozen-stock-release-ao"
while [ ! -f "$out/stock-release-ao-1497332747-head-rgbd-s03/sensor-replay.json" ];do sleep 3;done
if python3 - <<'PY'
from pathlib import Path
import json
files=list(Path('sim_kitting/fullstack/results/onboard').glob('stock-release-ao-*-s03/onboard-score.json'))
assert len(files)==2
for f in files:
 j=json.load(open(f))
 if any(e.get('event') in ('grip_held_above_receiver','grip_held_uncertain_receiver_clearance','near_seat_kinematics_release_permitted') for e in j['provenance']['vision']['events']):raise SystemExit(0)
raise SystemExit(1)
PY
then echo 'At least one complete physical source run exercised the release gate; conditional branch unnecessary.';exit 0;fi
for code in source-footing-an stock-release-ao;do
 cd "$root/onboard-frozen-$code"
 while find "$HOME/.cache/reel-to-real/interactive-orders" -type f -mmin -2| read -r line;do sleep 5;done
 nice -n 8 flock "$HOME/.cache/reel-to-real/onboard-gpu/2" venv/bin/python -u /tmp/r2r-prelower-release-branch.py "$out/source-footing-an-1059548187-head-rgbd-s03" "/tmp/r2r-resumed-$code.json" --order 0 --warp
done
