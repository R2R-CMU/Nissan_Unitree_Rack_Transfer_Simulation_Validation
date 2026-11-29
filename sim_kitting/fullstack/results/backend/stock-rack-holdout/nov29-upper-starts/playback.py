"""Check the station video routes and decode the final frames of all 32 films."""
import hashlib
import json
from pathlib import Path
import subprocess
import time
import sys
from urllib.request import Request,urlopen

root=Path('sim_kitting/fullstack/results/onboard').resolve()
study=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).parent
plan=json.loads((study/'protocol.json').read_text())
base='http://100.122.29.80:8770'
out={}
for order in plan['orders']:
    folder=root/f"{plan['cohort']}-{order['seed']}-head-rgbd-s{order['source']:02d}"
    final=folder/'recordings-final'
    while not (final/'film-verified.json').exists():
        time.sleep(3)
    get=lambda p:json.loads(p.read_text())
    manifest=get(final/'film-views.json')
    score=get(folder/'onboard-score.json')
    head=get(folder/'policy-head.json')
    verification=get(final/'film-verified.json')
    trace=score['provenance']['trajectory_sha256']
    assert head['trajectory_sha256']==manifest['trajectory_sha256']==verification['trace_sha256']==trace
    routes={cam:(final/props['file'],props['sha256']) for cam,props in manifest['views'].items()}
    routes['policy-head']=(folder/'policy-head.mp4',head['sha256'])
    assert len(routes)==8
    outputs={}
    for camera,(video,sha) in routes.items():
        url=base+'/api/whole-body/video/onboard-'+folder.name+'/'+camera
        with urlopen(Request(url,headers={'Range':'bytes=0-1'}),timeout=15) as resp:
            assert resp.status==206 and len(resp.read())==2
        info=json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames,avg_frame_rate,duration','-of','json',str(video)]))['streams'][0]
        frames=int(info['nb_frames']);duration=float(info['duration']);rate=info['avg_frame_rate'];n,d=map(int,rate.split('/'))
        assert abs(score['sim_seconds']-duration)<d/n+.003
        output=subprocess.check_output(['ffmpeg','-nostdin','-loglevel','error','-threads','1','-sseof','-0.12','-i',str(video),'-frames:v','1','-vf','scale=64:36','-f','rawvideo','-pix_fmt','rgb24','pipe:1'])
        assert len(output)==64*36*3
        outputs[camera]={'http':206,'fps':n/d,'frames':frames,'duration_s':duration,'sha256':sha,'near_end_frame_decoded':True}
    out[folder.name]=outputs
    (study/'playback.json').write_text(json.dumps(out,indent=2)+'\n')
    print('Verified',folder.name,len(outputs),flush=True)
