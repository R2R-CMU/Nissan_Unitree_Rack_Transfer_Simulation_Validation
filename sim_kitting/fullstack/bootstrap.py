"""Prepare the operator's whole-body controller and Blender on a new workstation."""
import json
import os
from pathlib import Path
import shutil
import subprocess

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
PRIVATE=Path.home()/'.local/state/r2r-kitting/whole-body-worker.json'

def runtime(folder, version, requirements, check):
    python=folder/'bin/python'
    if python.is_file() and subprocess.run([str(python),'-c',check],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0:
        return python
    uv=shutil.which('uv')
    if uv:
        subprocess.run([uv,'venv','--python',version,str(folder)],check=True)
        install=[uv,'pip','install','--python',str(python)]
    else:
        base=shutil.which('python'+version)
        if not base:
            raise SystemExit(f'Install uv or Python {version} to prepare the operator station.')
        subprocess.run([base,'-m','venv',str(folder)],check=True)
        install=[str(python),'-m','pip','install']
    subprocess.run(install+requirements,check=True)
    return python

def main():
    saved=json.loads(PRIVATE.read_text()) if PRIVATE.is_file() else {}
    current={**saved,**os.environ}
    for key in ('R2R_NATIVE_PYTHON','R2R_WARP_PYTHON','R2R_BLENDER_PYTHON'):
        if current.get(key) and not Path(current[key]).is_file():
            current.pop(key);saved.pop(key,None)
    if current.get('R2R_WARP_SSH'):
        # The relay only serves the browser. Both physics and Blender run on the worker.
        if not current.get('R2R_GPU_BLENDER_PYTHON'):
            raise SystemExit('Set R2R_GPU_BLENDER_PYTHON to the Blender interpreter on your GPU worker.')
        return
    if not current.get('R2R_WARP_PYTHON'):
        if not shutil.which('nvidia-smi'):
            print('Preview is available. To run a work order, connect the team GPU worker as described in the whole-body guide.')
            return
        python=runtime(HERE/'.factory-warp-env','3.12',['-r',str(HERE/'warp4-requirements.txt')],'import mujoco,mujoco_warp,onnxruntime,cv2; assert mujoco.__version__ == "4.0.1"')
        subprocess.run([str(python),'-m','sim_kitting.fullstack.configure'],cwd=ROOT,check=True)
        subprocess.run([str(python),'-c','import warp as w;raise SystemExit(0 if w.get_cuda_device_count() else 1)'],check=True)
        saved.update(R2R_WARP_PYTHON=str(python),R2R_WARP_SONIC='1',R2R_WORKCELL_STEP_MS='4',R2R_WORKCELL_PACE='1')
    if not current.get('R2R_GPU_BLENDER_PYTHON'):
        print('Preparing Blender on the GPU workstation.',flush=True)
        python=runtime(HERE/'.blender-env','3.11',['bpy==4.5.3','mujoco==3.3.7','numpy==1.26.4','imageio-ffmpeg==0.8.2','Pillow==12.3.0','moderngl==5.13.0','glcontext==3.1.0'],'import bpy,mujoco,imageio_ffmpeg,PIL,moderngl,glcontext')
        saved['R2R_GPU_BLENDER_PYTHON']=str(python)
    if saved:
        PRIVATE.parent.mkdir(parents=True,exist_ok=True)
        temp=PRIVATE.with_suffix('.tmp')
        temp.write_text(json.dumps(saved,indent=2)+'\n');temp.replace(PRIVATE)

if __name__=='__main__':main()
