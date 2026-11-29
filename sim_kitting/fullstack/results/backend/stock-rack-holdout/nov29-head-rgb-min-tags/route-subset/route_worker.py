"""Freeze the training-only tag selection. Retain original geometry, except for optical prints."""
from pathlib import Path
import sys
import json
import shutil
import tempfile
import time

study=Path(__file__).resolve().parent;sys.path.insert(0,str(study.parent))
import worker
plan=json.loads((study/'protocol.json').read_text()); selection=json.loads((study/'selected.json').read_text())
tree=lambda key: worker.deploy/('onboard-frozen-'+plan[key])
def freeze():
    if tree('candidate').exists():return
    with tempfile.TemporaryDirectory(dir=worker.deploy) as tmp:
        dst=Path(tmp)/'tree';shutil.copytree(tree('control'),dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        path=dst/'sim_kitting/fullstack/onboard_vision.py';text=path.read_text()
        assert text.count('    return tags\n')==1 and text.count("    scene = ET.tostring(root, encoding='unicode')")==1
        text=text.replace('def surveyed_tag_corners():','ROUTE_TAG_IDS = frozenset('+repr(tuple(selection['kept_ids']))+')\n\n\ndef surveyed_tag_corners():')
        text=text.replace('    return tags\n', '    return {tag:corners for tag,corners in tags.items() if tag in ROUTE_TAG_IDS}\n')
        text=text.replace("    scene = ET.tostring(root, encoding='unicode')","""    # Remove only the printed markers. Mounts, rack steel and all colliders stay in place.
    for parent in root.iter():
        for node in list(parent):
            name = node.get('name', '')
            if not name.startswith(('dock_tag_', 'onboard_tag_')):
                continue
            suffix = name.split('_', 2)[-1]
            if suffix.isdecimal() and int(suffix) not in ROUTE_TAG_IDS:
                if node.tag == 'geom':
                    assert node.get('contype') == node.get('conaffinity') == '0'
                assert node.tag in ('geom', 'material', 'texture')
                parent.remove(node)
    scene = ET.tostring(root, encoding='unicode')""")
        path.write_text(text); (path.parent/'results/onboard-audit.json').unlink(missing_ok=True);dst.rename(tree('candidate'))
def folder(arm,c):return worker.runs/f"{plan[arm]}-{c['seed']}-head-rgb-s08"
if __name__=='__main__':
    while len(list(study.parent.glob('stock*-views.json')))<6:time.sleep(3)
    freeze()
    if not (tree('candidate')/'sim_kitting/fullstack/results/onboard-audit.json').exists():
        worker.reserved(tree('candidate'),'-m','sim_kitting.fullstack.onboard_qualification')
    worker.run(tree('candidate'),'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; import json; a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); assert sorted(surveyed_tag_corners())=="+repr(selection['kept_ids'])+"; frozen_revision(HERE/'results/onboard',"+repr(plan['candidate'])+")")
    for case in plan['cases']:
        for arm in ('control','candidate'):
            base=tree(arm);run=folder(arm,case)
            if not (run/'onboard-score.json').is_file():
                if run.exists() and any(run.iterdir()):raise RuntimeError('Prior incomplete attempt: '+run.name)
                worker.reserved(base,'-m','sim_kitting.fullstack.onboard_trials',run,'--source',8,'--seed',case['seed'],'--profile','head-rgb','--cohort',plan[arm])
            if not (run/'sensor-replay.json').is_file():worker.run(base,'-m','sim_kitting.fullstack.onboard_replay',run)
        worker.run(tree('candidate'),study.parent/'audit.py',folder('control',case),folder('candidate',case),study/(str(case['seed'])+'.json'),study/'selected.json')
    for case in plan['cases']:
        for arm in ('control','candidate'):
            run=folder(arm,case);receipt=study/(run.name+'-views.json')
            if (study.parent/receipt.name).exists():continue
            if not receipt.exists():worker.reserved(worker.live,study.parent.parent/'nov29-all-cell-tag-comparison/view.py',run,receipt)
