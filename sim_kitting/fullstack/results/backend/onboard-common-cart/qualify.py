"""Check the complete cart and reproduce the three previously demonstrated controller paths."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import mujoco
import numpy as np
from .compact_cell import SEQUENCE,TARGETS
from .onboard_control import OnboardJob
from .onboard_flush import COLOUR_MARK,FlushSerialVision
from .onboard_mixed import PILLAR,HATCH,DOOR,MixedShipmentPolicy
from .onboard_replay import replay
from .onboard_trials import HERE, dump, fingerprints,policy_options

WINS=('flat-serial-g-83017-head-rgb-s08','receiver-l-3171226975-head-rgbd-s09','door-m-confirm-1700569-head-rgbd-s07')

def qualify():
    layouts={}
    for profile in ('head-rgbd','head-rgb'):
        j=OnboardJob(orders=list(zip(SEQUENCE,TARGETS)),sensor_profile=profile,**policy_options())
        try:
            m=j.model
            assert j.fixture_set=='shipment' and len(j.orders)==len(j.pocket_part_types)==15
            assert m.neq==0 and m.nmocap==0 and not np.any(j.upper)
            assert Counter(j.pocket_part_types.values())=={PILLAR:5,HATCH:5,DOOR:5}
            all_geoms=[m.geom(i).name for i in range(m.ngeom)]
            assert len([n for n in all_geoms if n.startswith('stock_label_')])==75
            for order in j.orders:
                fam,unit,slot=(order[n] for n in ('family','unit','target'))
                bid=m.body(unit).id
                gs=[n for n,bi in zip(all_geoms,m.geom_bodyid) if bi==bid]
                assert bool(any(COLOUR_MARK.fullmatch(n) for n in gs))==(fam==HATCH)
                assert m.jnt_type[m.body_jntadr[bid]]==mujoco.mjtJoint.mjJNT_FREE
                assert m.body_mass[bid]>0 and m.body_jntnum[bid]==1
                assert not np.any(m.jnt_bodyid[m.actuator_trnid[:,0]]==bid)
                d=m.geom(f'target_cell{slot+1:02d}_dunnage0')
                if fam==DOOR: assert np.allclose(d.size,[.066,.003,.042])
                if fam==HATCH: assert abs((d.pos[0]-d.size[0])-.4557)<.0001
            p=j.policy
            assert isinstance(p,MixedShipmentPolicy)
            for k,order in enumerate(j.orders):
                p.order_index=k
                p._select()
                assert isinstance(p.vision,FlushSerialVision)==(order['family']!=HATCH)
            layouts[profile]=dict(xml=sha256(j.xml.encode()).hexdigest(),parts=len(j.stock),pockets=len(j.pocket_part_types),
                                  fixture_types=dict(Counter(j.pocket_part_types.values())),policy_cameras=p.cameras)
        finally:j.close()
    assert layouts['head-rgb']['xml']==layouts['head-rgbd']['xml']
    root=HERE/'results/onboard'
    replayed=[]
    for run in WINS:
        result=replay(root/run,use_combined=True)
        assert result['passed'] and result['max_command_delta']<1e-7 and result['terminal_phase']=='finished'
        replayed.append(dict(run=run,**result))
    audit=json.loads((HERE/'results/onboard-audit.json').read_text())
    assert audit['passed'] and audit['source_hashes']==fingerprints()
    dump(root/'common-cart-u-qualification.json',dict(passed=True,layouts=layouts,replayed_originals=replayed,
                                                      policy_options=policy_options(),source_hashes=fingerprints()))
    print('Full cart geometry, sensor isolation and three full original command streams passed.',flush=True)
if __name__=='__main__':qualify()
