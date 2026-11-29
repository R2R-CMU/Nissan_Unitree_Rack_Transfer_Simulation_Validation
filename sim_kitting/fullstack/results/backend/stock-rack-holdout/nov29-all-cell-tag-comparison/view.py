"""Verify station camera movies against the archived physics run and decode near the end."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from urllib.request import Request,urlopen
blender_env=Path.home()/'.local/share/r2r-blender-4.5'
if Path(sys.prefix)!=blender_env:
    python=str(blender_env/'bin/python')
    os.execv(python,[python,'-u',*sys.argv])
from sim_kitting.fullstack.onboard_portal import read,render
from sim_kitting.fullstack.onboard_movies import verify,verified

folder,output=map(Path,sys.argv[1:])
score=read(folder/'onboard-score.json')
with (folder/'.onboard-film.lock').open('a') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX)
    if not verified(folder,score):
        blender=str(Path.home()/'.local/share/r2r-blender-4.5/bin/python')
        render(folder,blender,True,{})
    films=verify(folder)
final=folder/'recordings-final'
manifest=read(final/'film-views.json')
head=read(folder/'policy-head.json')
trace=score['provenance']['trajectory_sha256']
assert manifest['trajectory_sha256']==films['trace_sha256']==head['trajectory_sha256']==trace
views={key:(final/v['file'],v['sha256']) for key,v in manifest['views'].items()}
views['policy-head']=(folder/'policy-head.mp4',head['sha256'])
assert set(views)=={'head','wide','robot','eye','grip','source','destination','policy-head'}
proof={}
for key,(path,digest) in views.items():
    with path.open('rb') as f:actual=hashlib.file_digest(f,'sha256').hexdigest()
    assert actual==digest
    url='http://100.122.29.80:8770/api/whole-body/video/onboard-'+folder.name+'/'+key
    with urlopen(Request(url,headers={'Range':'bytes=0-1'}),timeout=20) as resp:
        assert resp.status==206 and len(resp.read())==2
    info=json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames,avg_frame_rate,duration','-of','json',str(path)]))['streams'][0]
    n,d=map(int,info['avg_frame_rate'].split('/'))
    assert abs(float(info['duration'])-score['sim_seconds'])<d/n+.003
    pix=subprocess.check_output(['ffmpeg','-nostdin','-loglevel','error','-threads','1','-sseof','-0.12','-i',str(path),'-frames:v','1','-vf','scale=64:36','-f','rawvideo','-pix_fmt','rgb24','pipe:1'])
    assert len(pix)==64*36*3
    proof[key]={'sha256':actual,'duration_s':float(info['duration']),'frames':int(info['nb_frames']),'http':206,'near_end_frame_decoded':True}
output.write_text(json.dumps({'run':folder.name,'trajectory_sha256':trace,'views':proof},indent=2)+'\n')
print('Verified all eight terminal views',folder.name,flush=True)
