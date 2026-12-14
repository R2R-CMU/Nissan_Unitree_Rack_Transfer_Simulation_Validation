"""No animation layers. All viewer-only views replay identical 25 Hz simulator states."""
import argparse,sys,time,subprocess,os
from pathlib import Path
import numpy as np
import mujoco as mj
from .job import read,save,sha,STORE,ROOT

CAMERAS={'overview':'Cell','follow':'Follow','grip':'Right hand','g1_head_rgb':'Head camera',
         'source':'Source','destination':'Destination','aisle':'Aisle'}

def view(renderer,m,d,name):
    cam=name
    if name in ('follow','grip'):
        cam=mj.MjvCamera()
        mj.mjv_defaultCamera(cam)
        cam.type=mj.mjtCamera.mjCAMERA_FREE
        body=d.body('pelvis' if name=='follow' else 'right_wrist_yaw_link')
        R=d.body('pelvis').xmat
        yaw=np.rad2deg(np.arctan2(R[3],R[0]))
        if name=='follow':
            cam.lookat[:]=body.xpos+[.12,0,.12]
            cam.azimuth=yaw+52;cam.distance=1.83;cam.elevation=-16
        else:
            cam.lookat[:]=body.xpos+np.array([R[0],R[3],0])*.09
            cam.azimuth=yaw+55;cam.distance=.51;cam.elevation=-13
    elif name not in CAMERAS:raise ValueError(name)
    renderer.update_scene(d,camera=cam)
    return renderer.render()

def render(folder,views=tuple(CAMERAS),width=768):
    from .engine import model
    before=time.monotonic()
    m=model((folder/'scene.xml').read_text())
    d=mj.MjData(m)
    with np.load(folder/'trajectory.npz',allow_pickle=False) as a:
        q=a['qpos'];t=a['time'];fps=int(a['fps'])
        assert q.shape==(len(t),m.nq) and np.isfinite(q).all()
        assert np.max(np.abs(t-np.arange(len(q))/fps))<.001
    h=width*9//16
    movies=folder/'movies';movies.mkdir(exist_ok=True)
    procs={}
    try:
        for name in views:
            if name not in CAMERAS:raise ValueError(name)
            args=['ffmpeg','-loglevel','error','-nostdin','-y','-f','rawvideo','-framerate',str(fps),
                  '-pix_fmt','rgb24','-s',f'{width}x{h}','-i','pipe:0','-an','-threads','1','-c:v','libx264',
                  '-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(movies/(name+'.tmp.mp4'))]
            procs[name]=subprocess.Popen(args,stdin=subprocess.PIPE)
        with mj.Renderer(m,height=h,width=width,max_geom=max(5200,m.ngeom+250)) as renderer:
            for i,pose in enumerate(q):
                d.qpos[:]=pose;d.time=t[i]
                mj.mj_forward(m,d)
                for name,out in procs.items():out.stdin.write(view(renderer,m,d,name).tobytes())
                if not i%10:save(folder/'encoding.json',dict(frames=len(q),frame=i+1))
    finally:
        for out in procs.values():
            try:out.stdin.close()
            except BrokenPipeError:pass
        for out in procs.values():out.wait()
    for name,out in procs.items():
        if out.returncode:raise ValueError('Encoding failed: '+name)
        path=movies/(name+'.tmp.mp4')
        frames=subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames','-of','csv=p=0',str(path)])
        if int(frames)!=len(q):raise ValueError('Truncated video: '+name)
        path.replace(movies/(name+'.mp4'))
    stats=dict(fps=fps,frames=len(q),duration=len(q)/fps,width=width,height=h,
        encoding_s=round(time.monotonic()-before,3),trajectory_sha256=sha(folder/'trajectory.npz'),
        views={v:sha(movies/(v+'.mp4')) for v in views})
    save(folder/'movies.json',stats)
    print(folder.name,len(q),list(views),stats['encoding_s'],flush=True)

def blender(folder,still):
    cmd=os.environ.get('TRIM_BLENDER',str(Path.home()/'.local/share/r2r-blender-4.5/bin/python'))
    scene=folder/'blender.xml'
    scene.write_text((folder/'scene.xml').read_text().replace('meshdir="."',f'meshdir="{ROOT}"'))
    blend=folder/'replay.blend'
    subprocess.run([cmd,'-B',str(ROOT/'tools/blender_build.py'),'--scene',str(scene),
        '--trajectory',str(folder/'trajectory.npz'),'--save',str(blend),'--fps','25','--samples','8'],check=True)
    if still:subprocess.run([cmd,'-B',str(Path(__file__).with_name('check_blender.py')),str(folder)],check=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('run');p.add_argument('--blender',action='store_true')
    p.add_argument('--still',action='store_true')
    p.add_argument('--width',type=int,default=768)
    args=p.parse_args()
    f=STORE/args.run
    if args.blender:blender(f,args.still)
    else:render(f,width=args.width)

