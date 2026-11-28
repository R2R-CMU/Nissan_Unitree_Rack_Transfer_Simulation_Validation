"""Build real-time wrist replays from the RGB inputs actually received during a trial."""
import argparse
import fcntl
from hashlib import sha256
import json
from pathlib import Path
import time

from .blender_priority import interactive_checkpoint
from .onboard_portal import policy_film, read, write


def archive(folder,score,wait):
    import imageio_ffmpeg
    import numpy as np
    from PIL import Image, ImageDraw
    index=folder/'sensors'/'exposures.json'
    if score['profile']!='head-wrist-rgbd' or not index.is_file():
        return False
    if policy_film(folder,score,'wrist'):
        return True
    raw=index.read_bytes()
    exposures=[r for r in json.loads(raw) if r['camera']=='wrist']
    if not exposures:
        return False
    if any(b['t']<a['t'] for a,b in zip(exposures,exposures[1:])):
        raise ValueError('Wrist exposures arrived out of order.')
    def pixels(row):
        source=index.parent/row['rgb']
        if source.parent!=index.parent:
            raise ValueError('Unexpected wrist input path.')
        with Image.open(source) as png:
            img=png.convert('RGB')
        if sha256(img.tobytes()).hexdigest()!=row['rgb_sha256']:
            raise ValueError('Wrist input differs from its recorded pixel hash.')
        return img
    first=pixels(exposures[0])
    blank=Image.new('RGB',first.size,(24,29,32))
    ImageDraw.Draw(blank).text((10,first.height//2),'Waiting for the first wrist exposure',fill='white')
    active=blank.tobytes()
    with np.load(folder/'trajectory.npz',allow_pickle=False) as trace:
        duration=float(trace['time'][-1])
    if abs(duration-score['sim_seconds'])>.00051:
        raise ValueError('Scorer duration differs from the terminal physics sample.')
    fps=25;frames=max(1,round(duration*fps))
    dest=folder/'policy-wrist.mp4';pending=folder/'policy-wrist.partial.mp4'
    encoder=imageio_ffmpeg.write_frames(str(pending),first.size,fps=fps,codec='libx264',
        pix_fmt_in='rgb24',pix_fmt_out='yuv420p',macro_block_size=1,quality=None,
        output_params=['-threads','1','-preset','veryfast','-crf','16','-movflags','+faststart'])
    i=0;blank_frames=0
    try:
        encoder.send(None)
        for n in range(frames):
            wait()
            stamp=duration if n==frames-1 else n/fps
            while i<len(exposures) and exposures[i]['t']<=stamp+.00001:
                active=(first if i==0 else pixels(exposures[i])).tobytes()
                i+=1
            blank_frames+=i==0
            encoder.send(active)
    finally:
        encoder.close()
    if i!=len(exposures):
        raise ValueError('Wrist input arrived after terminal trial time.')
    pending.replace(dest)
    write(folder/'policy-wrist.json',dict(camera='wrist',frames=frames,fps=fps,duration_s=frames/fps,
        trajectory_sha256=score['provenance']['trajectory_sha256'],source_index_sha256=sha256(raw).hexdigest(),
        sha256=sha256(dest.read_bytes()).hexdigest(),unique_wrist_exposures=i,frames_before_first_input=blank_frames,
        first_exposure_s=exposures[0]['t'],last_exposure_s=exposures[-1]['t'],
        method='Most recent original wrist RGB exposure at each simulation time. Each source PNG was checked against the recorded input hash.'))
    return True


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path);p.add_argument('--watch',action='store_true')
    a=p.parse_args();wait=interactive_checkpoint(True)
    while True:
        cases=[(f.parent,read(f)) for f in a.root.glob('*/onboard-score.json')]
        candidates=[(f,s) for f,s in cases if s.get('profile')=='head-wrist-rgbd' and
                    (f/'sensors'/'exposures.json').is_file() and not policy_film(f,s,'wrist')]
        candidates.sort(key=lambda case:(case[1]['kind']!='shipment',not case[1]['accepted'],
                                         case[1].get('cohort')!='inspection-d',case[0].name))
        for folder,score in candidates:
            wait()
            with (folder/'.wrist-film.lock').open('a+') as lock:
                try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:continue
                try:
                    if archive(folder,score,wait):print('Verified original wrist input:',folder.name,flush=True)
                except (OSError,ValueError) as exc:
                    print('Wrist replay unavailable:',folder.name,str(exc),flush=True)
        if not a.watch:return
        time.sleep(25)


if __name__=='__main__':
    main()
