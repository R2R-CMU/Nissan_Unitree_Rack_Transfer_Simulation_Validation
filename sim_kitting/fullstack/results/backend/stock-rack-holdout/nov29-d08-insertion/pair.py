"""Check unchanged geometry, starting state, physical devices and physical verdict."""
from hashlib import sha256
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET
import numpy as np
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
a,b,p=map(Path,sys.argv[1:])
def scene_identity(path,cohort):
    raw=path.read_bytes()
    tree=Path.home()/'.local/share/reel-to-real'/('onboard-frozen-'+cohort)
    doc=ET.fromstring(raw)
    hashes={}
    mesh_root=Path(doc.find('compiler').get('meshdir'))
    for node in doc.findall('./asset/*'):
        if 'file' not in node.attrib:continue
        filepath=Path(node.get('file'))
        if not filepath.is_absolute():
            filepath=mesh_root/filepath if node.tag=='mesh' else path.parent/filepath
        hashes[(node.tag,node.get('name',filepath.name))]=sha256(filepath.read_bytes()).hexdigest()
    return sha256(raw.replace(str(tree).encode(),b'FROZEN_TREE')+repr(sorted(hashes.items())).encode()).hexdigest()
def read(folder):
    s=json.loads((folder/'onboard-score.json').read_text())
    r=json.loads((folder/'sensor-replay.json').read_text())
    assert s['profile']=='head-rgb' and r['passed'] and r['max_command_delta']==0
    assert s['provenance']['audit_passed'] and s['provenance']['vision']['gait']=='sonic-aisle'
    assert len(surveyed_tag_corners())==13 and not list((folder/'sensors').glob('*depth*'))
    proof=s['by_order'][0]
    with np.load(folder/'trajectory.npz') as t:
        digest=sha256(b''.join(t[k][0].tobytes() for k in ['qpos','qvel','ctrl'])).hexdigest()
    events=json.loads((folder/'events.json').read_text()) if (folder/'events.json').is_file() else []
    return {'run':folder.name,'score':proof,'completed':s['completed_without_help'],'drops':s['drops'],
            'help':s['operator_interventions'],'stop':s['stop'],'time_s':s['sim_seconds'],
            'training':s['training_episodes'],'hardware':s['hardware'],'april_tags':sorted(surveyed_tag_corners()),
            'trajectory_sha256':s['provenance']['trajectory_sha256'],'replay':r,'code':s['provenance']['code_sha256'],
            'initial_hash':digest,'scene_sha256':scene_identity(folder/'scene.xml',s['cohort']),
            'calibration_sha256':scene_identity(folder/'robot-calibration.xml',s['cohort']),
            'work_order_sha256':sha256((folder/'work-order.json').read_bytes()).hexdigest(),'seed':s['seed']}
x,y=read(a),read(b)
for k in ('scene_sha256','calibration_sha256','initial_hash','work_order_sha256','seed','april_tags'):assert x[k]==y[k],k
delta=[k for k,v in x['code'].items() if y['code'].get(k)!=v];assert delta==['physics.py'],delta
p.write_text(json.dumps({'control':x,'candidate':y,'changed_code':delta},indent=2)+'\n')
print('Pair',x['seed'],x['completed'],y['completed'],x['time_s'],y['time_s'],flush=True)
