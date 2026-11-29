"""Execute physically matched marker layouts and capture all trial evidence."""
import importlib.util,json,shutil,sys,tempfile
from pathlib import Path
study=Path(__file__).resolve().parent
parent=study.parent/'nov29-head-rgb-min-tags'
spec=importlib.util.spec_from_file_location('station',study.parent/'nov29-no-part-tags/trial.py');w=importlib.util.module_from_spec(spec);spec.loader.exec_module(w)
w.lease=w.lease.with_name('1')
cfg=json.loads((study/'protocol.json').read_text())
def tree(arm):return w.deployments/('onboard-frozen-'+cfg[arm])
def folder(arm,case):return w.runs/f"{cfg[arm]}-{case['seed']}-head-rgb-s08"
def freeze(arm,ids):
    if tree(arm).exists():return
    with tempfile.TemporaryDirectory(dir=w.deployments) as tmp:
        root=Path(tmp)/'tree'
        shutil.copytree(tree('control'),root,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        p=root/'sim_kitting/fullstack/onboard_vision.py';text=p.read_text()
        old='ROUTE_TAG_IDS = frozenset((106, 107, 110, 197, 198, 199, 302, 307, 309, 312, 337, 339, 344))'
        assert text.count(old)==1
        p.write_text(text.replace(old,'ROUTE_TAG_IDS = frozenset('+repr(tuple(ids))+')'))
        (p.parent/'results/onboard-audit.json').unlink(missing_ok=True)
        root.rename(tree(arm))
if __name__=='__main__':
    if not (study/'reduced-layout.json').exists():w.run(tree('control'),study/'choose_layout.py')
    for arm in ('reduced','zero'):
        ids=json.loads((study/(arm+'-layout.json')).read_text())['kept_ids'];freeze(arm,ids)
        if not (tree(arm)/'sim_kitting/fullstack/results/onboard-audit.json').is_file():w.reserved(tree(arm),'-m','sim_kitting.fullstack.onboard_qualification')
        w.run(tree(arm),'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints() and sorted(surveyed_tag_corners())=="+repr(ids)+";frozen_revision(HERE/'results/onboard',"+repr(cfg[arm])+")")
    for case in cfg['cases']:
        for arm in ('zero','reduced'):
            run=folder(arm,case)
            if not (run/'onboard-score.json').exists():
                if run.exists() and any(run.iterdir()):raise RuntimeError(f'Incomplete order retained at {run}')
                w.reserved(tree(arm),'-m','sim_kitting.fullstack.onboard_trials',run,'--source',8,'--seed',case['seed'],'--profile','head-rgb','--cohort',cfg[arm])
            if not (run/'sensor-replay.json').is_file():w.run(tree(arm),'-m','sim_kitting.fullstack.onboard_replay',run)
            audit=study/(run.name+'-audit.json')
            if not audit.is_file():w.run(tree(arm),parent/'audit.py',folder('control',case),run,audit,study/(arm+'-layout.json'))
    for case in cfg['cases']:
        for arm in ('zero','reduced'):
            run=folder(arm,case);out=study/(run.name+'-views.json')
            if not out.is_file():w.reserved(w.live,study.parent/'nov29-all-cell-tag-comparison/view.py',run,out)
