set -eu
root="$HOME/.local/share/reel-to-real/onboard-frozen-common-v"
cd "$root"
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1
if [ ! -f sim_kitting/fullstack/results/onboard-audit.json ]; then
 venv/bin/python -u -m sim_kitting.fullstack.onboard_qualification
fi
venv/bin/python - <<'PY'
from sim_kitting.fullstack.onboard_campaign import frozen_revision
from sim_kitting.fullstack.onboard_trials import HERE,dump,fingerprints,policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.compact_cell import SEQUENCE,TARGETS
from hashlib import sha256
from pathlib import Path
import json
j=OnboardJob(orders=list(zip(SEQUENCE,TARGETS)),sensor_profile='head-rgbd',**policy_options())
try:
    assert j.policy.rack_relative_pillar_release and j.fixture_set=='shipment' and len(j.orders)==15
    from xml.etree import ElementTree as ET
    new_root=HERE.parents[1]
    old_root=new_root.parent/'onboard-frozen-common-u'
    old_scene=j.xml.replace(str(new_root),str(old_root))
    asset_checks=0
    for e in ET.fromstring(j.xml).iter():
        for tag, path in e.attrib.items():
            if not path.startswith(str(new_root)+'/'):
                continue
            a=Path(path); b=old_root/a.relative_to(new_root)
            if a.is_dir():
                assert a.resolve()==b.resolve(),(a,b)
            else:
                assert a.is_file() and b.is_file() and a.read_bytes()==b.read_bytes(),(a,b)
            asset_checks+=1
    assert asset_checks>0
    scene=sha256(old_scene.encode()).hexdigest()
finally:j.close()
root=HERE/'results/onboard'
u=json.loads((root/'common-cart-u-qualification.json').read_text())
assert scene==u['layouts']['head-rgbd']['xml']==u['layouts']['head-rgb']['xml']
audit=json.loads((HERE/'results/onboard-audit.json').read_text())
assert audit['passed'] and audit['source_hashes']==fingerprints()
controls=[json.loads((Path('/tmp')/f'r2r-common-inspect-warp-{x}.json').read_text()) for x in ('base','rack')]
assert not controls[0]['accepted'] and controls[1]['accepted']
assert controls[0]['source_trace_sha256']==controls[1]['source_trace_sha256']
for c in controls: assert c['checks'][-1]['target_mm']<15 and c['checks'][-1]['angle']<5
frozen_revision(root,'common-cart-v')
dump(root/'common-cart-v-qualification.json',dict(passed=True,source_hashes=fingerprints(),settings=policy_options(),
     layout_sha256=scene,absolute_assets_matched=asset_checks,positive_and_negative='See physical branches and five recorded optical sequences.',
     branches=[{'accepted_at_s':c['accepted'],'terminal':c['phase'],'verified_from_same_physical_tick':c['restored_tick'],'final':c['checks'][-1]} for c in controls],
     source_run='common-cart-u-901009688-head-rgbd-shipment',matched_seed=901009688,
     experimental_scope='New full shipment at the same start used to develop a B-pillar placement check from fixed pocket and part labels in the same head exposure.'))
PY
dir=sim_kitting/fullstack/results/onboard/common-cart-v-901009688-head-rgbd-shipment
if [ ! -e "$dir/onboard-score.json" ]; then
 flock "$HOME/.cache/reel-to-real/onboard-gpu/3" venv/bin/python -u -m sim_kitting.fullstack.onboard_trials "$dir" --profile head-rgbd --seed 901009688 --cohort common-cart-v
fi
venv/bin/python -u -m sim_kitting.fullstack.onboard_replay "$dir"
