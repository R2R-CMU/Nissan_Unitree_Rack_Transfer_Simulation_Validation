"""Sensitivity of one dynamic, optically navigated rack job to payload and grip material."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .physics import RackJob, RESULTS, make_scene
from ..physics.scene import PARTS


def evaluate(case):
    part,mass,friction,seed=case
    xml=ET.fromstring(make_scene(part))
    body=xml.find(".//body[@name='part']")
    for geom in body.findall('geom'):
        old=float(geom.get('mass','0'))
        if old:
            geom.set('mass',str(old*mass/PARTS[part]['mass']))
            if friction is not None:
                # A measured interface coefficient supersedes either body's material.
                geom.set('friction',f'{friction} .015 .001')
                geom.set('priority','1')
    model=mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
    job=RackJob(part,1,1,seed,use_navigation=True,model=model)
    try:
        while job.status=='running':
            job.step()
        r=job.summary()
        return dict(part=part,mass_kg=float(model.body('part').mass[0]),grip_sliding_friction=friction or 1.7,
                    seed=seed,success=r['success'],clean_part_passage=r['clean_success'],
                    operator_reason=r['final_phase'],time_s=r['t'],position_error_m=r['error_m'],
                    drop=r['part_dropped'],clean_robot_fixture_interface=not r['robot_fixture_contacts'])
    finally:
        job.nav.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=RESULTS/'load-sensitivity.json')
    p.add_argument('--workers',type=int,default=2)
    a=p.parse_args()
    cases=[('air_duct',mass,friction,0) for mass in (.095,.5,1.,2.) for friction in (None,.65)]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        rows=list(pool.map(evaluate,cases))
    result=dict(scope='One center-slot job for each mass and material assumption; both racks fixed, same part envelope and code policy.',
                engine='native MuJoCo',rows=rows)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(rows,indent=2))


if __name__=='__main__':
    main()
