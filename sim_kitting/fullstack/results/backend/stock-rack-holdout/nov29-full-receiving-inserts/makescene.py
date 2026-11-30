import sys
from pathlib import Path
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_trials import policy_options, HERE
from sim_kitting.fullstack.compact_cell import SEQUENCE,TARGETS
import json
job=OnboardJob(orders=list(zip(SEQUENCE,TARGETS)),sensor_profile='head-rgb',seed=0,fixture_set='pilot',gait='sonic-aisle',models=HERE/'.sonic-models',**policy_options())
out=Path(sys.argv[1]); out.mkdir(parents=True,exist_ok=True); (out/'scene.xml').write_text(job.xml); (out/'summary.json').write_text(json.dumps(dict(orders=job.orders))); print(job.fixture_set, job.pocket_part_types); job.close()
