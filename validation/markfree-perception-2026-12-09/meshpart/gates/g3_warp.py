"""G3: MJWarp put_model + 50 GPU steps on the option-on (mesh pillar) scene. Holds the GPU lock while running.
Usage (fork root, PYTHONPATH=fork): g3_warp.py <mesh.xml> <out.json>"""
import fcntl, json, sys, time
from pathlib import Path
import numpy as np
import mujoco
LOCK = '/home/r2r/.cache/reel-to-real/onboard-gpu/3'
xml_path, out_path = sys.argv[1], sys.argv[2]
fh = open(LOCK, 'a')
while True:
    try:
        fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
    except BlockingIOError:
        time.sleep(10)
print('lock acquired', flush=True)
from sim_kitting.fullstack.warp_backend import WarpStepper
model = mujoco.MjModel.from_xml_string(open(xml_path).read())
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
t0 = time.time()
backend = WarpStepper(model, data, device='cuda:0', nconmax=720, njmax=1920)
for _ in range(50):
    backend(model, data)
ok = bool(np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel)))
result = dict(put_model='OK', steps=50, finite=ok, ncon=int(data.ncon), sim_time=float(data.time),
              seconds=round(time.time() - t0, 2))
try:
    result['evidence'] = {k: (v if isinstance(v, (int, float, bool, str)) else str(v)) for k, v in backend.evidence().items()}
except Exception as exc:
    result['evidence_error'] = repr(exc)
Path(out_path).write_text(json.dumps(result, indent=1) + '\n')
print(json.dumps(result)[:800])
fcntl.flock(fh, fcntl.LOCK_UN)
