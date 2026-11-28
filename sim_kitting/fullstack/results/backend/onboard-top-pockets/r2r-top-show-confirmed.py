"""Render D03 clips from actual recorded generalized coordinates using Blender scene geometry."""
from pathlib import Path
import json,sys,hashlib
import numpy as np,imageio_ffmpeg
from PIL import ImageFont,ImageDraw,Image
from sim_kitting.fullstack.blender_live import CameraRig
from sim_kitting.fullstack.blender_replay import point_camera
root,out=map(Path,sys.argv[1:]);size=(720,432);fps=25;start=30.;end=40.062
t=np.load(root/'trajectory.npz');rig=CameraRig(root,'5090',*size)
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',20)
sink=imageio_ffmpeg.write_frames(str(out),size,fps=fps,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',macro_block_size=1,output_params=['-threads','1','-preset','veryfast','-crf','16','-movflags','+faststart']);sink.send(None)
samples=np.arange(start,end+.001,1/fps);samples[-1]=end
for j,stamp in enumerate(samples):
 i=int(np.argmin(np.abs(t['time']-stamp)));rig.pose(t['qpos'][i],'part_03');rig.viewport.pose(rig.data);point_camera(rig.camera,(-.11,2.04,1.19),(.38,1.39,1.47),45);img=rig.viewport.image(rig.camera);phase=str(t['phase'][i])
 label={'preinsert':'Approach','insert':'Insert','lower':'Lower','open':'Release','withdraw':'Withdraw','verify_placement':'Check placement','placement_unverified_by_camera':'Operator requested'}.get(phase,phase)
 draw=ImageDraw.Draw(img);draw.rounded_rectangle((12,12,226,47),8,fill=(20,27,32));draw.text((24,17),f'{stamp:.1f} s   {label}',font=font,fill='white')
 sink.send(img.tobytes())
 if j in (77,98,215):img.save(out.with_name(out.stem+f'-{j}.jpg'),quality=93)
sink.close();rig.close();proof=dict(frames=j+1,fps=fps,duration_s=(j+1)/fps,start=start,end=round(stamp,3),renderer=rig.viewport.renderer,device=rig.viewport.runtime,trajectory_sha256=hashlib.sha256((root/'trajectory.npz').read_bytes()).hexdigest(),scene_sha256=hashlib.sha256((root/'scene.xml').read_bytes()).hexdigest(),output_sha256=hashlib.sha256(out.read_bytes()).hexdigest());out.with_suffix('.json').write_text(json.dumps(proof,indent=2)+'\n');print(json.dumps(proof))
