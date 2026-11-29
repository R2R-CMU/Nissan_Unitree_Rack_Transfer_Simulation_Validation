from pathlib import Path
import os,sys,subprocess,time,json
r=Path.home()/'.local/share/reel-to-real'; study=Path(__file__).resolve().parent; cfg=json.loads((study/'protocol.json').read_text())
for cohort,repo in [('stock-pilot-am','onboard-frozen-stock-pilot-am'),(cfg['new_reduced'],'onboard-frozen-stock-tags94-ba'),(cfg['new_controls'],'onboard-frozen-stock-pilot-am')]:
    tree=r/repo
    for s,seed,part in cfg['starting_sources']:
        name=f'{cohort}-{seed}-head-rgbd-s{s:02d}';folder=tree/'sim_kitting/fullstack/results/onboard'/name
        out=study/f'{name}-audit.json'
        while not (folder/'sensor-replay.json').exists():time.sleep(3)
        if not out.exists():
            subprocess.run([str(tree/'venv/bin/python'),str(study/'verify_layout.py'),str(folder),str(out)],check=True,cwd=tree,
                    env={**os.environ,'PYTHONPATH':str(tree),'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'})
