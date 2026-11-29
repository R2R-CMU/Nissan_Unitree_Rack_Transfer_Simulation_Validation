"""Freeze one optical layout and qualify its real head camera and proprioceptive inputs."""
from pathlib import Path
import json
import shutil
import sys
import tempfile

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parents[1]/'nov29-head-rgb-min-tags'))
import worker
plan=json.loads((study/'protocol.json').read_text())
tree=lambda arm:worker.deploy/('onboard-frozen-'+plan[arm])

def freeze():
    solution=json.loads((study/'selected.json').read_text())
    old=tuple(plan['existing_ids']);new=tuple(solution['kept_ids'])
    assert len(set(new))==len(old)==13 and new!=old
    if not tree('candidate').is_dir():
        with tempfile.TemporaryDirectory(dir=worker.deploy) as temp:
            dst=Path(temp)/'candidate'
            shutil.copytree(tree('control'),dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
            m=dst/'sim_kitting/fullstack/onboard_vision.py'
            source=m.read_text()
            key='ROUTE_TAG_IDS = frozenset('+repr(old)+')'
            assert source.count(key)==1
            m.write_text(source.replace(key,'ROUTE_TAG_IDS = frozenset('+repr(new)+')'))
            (m.parent/'results/onboard-audit.json').unlink()
            dst.rename(tree('candidate'))
    if not (tree('candidate')/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        worker.reserved(tree('candidate'),'-m','sim_kitting.fullstack.onboard_qualification')
    worker.run(tree('candidate'),'-c',
        "import json; from sim_kitting.fullstack.onboard_trials import HERE, fingerprints; "
        "from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
        "from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert a['passed'] and a['source_hashes']==fingerprints(); "
        f"assert tuple(sorted(surveyed_tag_corners()))=={new}; "
        f"frozen_revision(HERE/'results/onboard',{plan['candidate']!r})")

if __name__=='__main__':
    freeze()
