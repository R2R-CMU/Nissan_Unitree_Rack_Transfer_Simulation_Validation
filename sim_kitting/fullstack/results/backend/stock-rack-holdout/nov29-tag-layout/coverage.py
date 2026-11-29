"""Same-path optical comparison on archived original head images, after the physical run."""
from collections import Counter
import json
from pathlib import Path
import cv2
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from verify_layout import count,missing_ids
from paired_view import detections

def evaluate(folder,source):
    detector=PrintedPartReader().detector
    fixed={i for i in count(folder/'scene.xml') if i<400}
    requested=set(range(400+5*(source-1),400+5*source))
    keep=fixed|requested;removed=missing_ids()
    counts=Counter();examples={}
    photos=folder/'sensors'
    for r in json.loads((photos/'exposures.json').read_text()):
        image=cv2.imread(str(photos/r['rgb']))
        ids=set(detections(detector,image))
        counts['frames']+=1
        for name,allow,minimum in [('fixed_1',fixed,1),('fixed_2',fixed,2),('requested_serial',requested,1)]:
            alltags=ids&allow; retained=alltags-removed
            if len(alltags)>=minimum:
                counts[name+'_full']+=1
                if len(retained)>=minimum:counts[name+'_retained']+=1
                else:
                    counts[name+'_lost']+=1
                    if name not in examples:examples[name]=dict(time_s=r['t'],rgb=r['rgb'],visible_ids=sorted(alltags),retained_ids=sorted(retained))
    return dict(source=source,trial=folder.name,counts=dict(counts),first_lost_examples=examples)
if __name__=='__main__':
    cv2.setNumThreads(1)
    study=Path(__file__).parent;c=json.loads((study/'protocol.json').read_text())
    root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
    rows=[evaluate(root/f"stock-pilot-am-{seed}-head-rgbd-s{source:02d}",source) for source,seed,_ in c['starting_sources']]
    total=sum((Counter(row['counts']) for row in rows),Counter())
    (study/'same-path-optical-coverage.json').write_text(json.dumps(dict(description='Post-run counting of printed IDs decoded from identical original RGB images. No change of camera pose. No extra physical orders or inference from masked images.',total=dict(total),runs=rows),indent=2))
    print(dict(total),flush=True)
