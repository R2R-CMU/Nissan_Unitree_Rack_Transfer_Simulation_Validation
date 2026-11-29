"""Measure exactly which original optical observations the frozen controller used in each phase."""
from collections import Counter,defaultdict
from hashlib import sha256
import json
from pathlib import Path
import sys
from unittest.mock import patch
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay
folder,out=map(Path,sys.argv[1:])
expected={row['t']:row['rgb_sha256'] for row in json.loads((folder/'sensors/exposures.json').read_text())}
fresh=set()
phases=defaultdict(lambda:{'first_s':None,'last_s':None,'head_exposures':0,'accepted_rack_pose_updates':0,'workpiece_pose_measurements':0,'decoded_ids':set()})
original=OnboardPolicy.update
def tag_inputs(self,sample,frames):
    phase=self.phase
    beforefix=self.nav.fixes
    beforepart=self.fixes.get('head_part',0)
    command=original(self,sample,frames)
    frame=self.camera_frames.get('head')
    if frame is None or expected.get(frame.timestamp)!=sha256(frame.rgb.tobytes()).hexdigest():return command
    assert frame.timestamp not in fresh and frame.depth is None
    fresh.add(frame.timestamp)
    entry=phases[phase]
    if entry['first_s'] is None:entry['first_s']=round(float(frame.timestamp),3)
    entry['last_s']=round(float(frame.timestamp),3)
    entry['head_exposures']+=1
    entry['accepted_rack_pose_updates']+=int(self.nav.fixes-beforefix)
    entry['workpiece_pose_measurements']+=int(self.fixes.get('head_part',0)-beforepart)
    entry['decoded_ids'].update(map(int,self.nav.tag_ids))
    return command
with patch.object(OnboardPolicy,'update',tag_inputs):r=replay(folder)
assert set(expected)==fresh and r['passed'] and r['max_command_delta']==0
for entry in phases.values():entry['decoded_ids']=sorted(entry['decoded_ids'])
out.write_text(json.dumps({'run':folder.name,'head_exposures':len(fresh),'phases':dict(phases),'ticks':r['ticks'],'command_error':r['max_command_delta']},indent=2)+'\n')
