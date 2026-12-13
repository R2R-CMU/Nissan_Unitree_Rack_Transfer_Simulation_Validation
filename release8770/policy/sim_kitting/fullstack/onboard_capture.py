"""Record optical payloads at the hardware boundary, before estimator processing."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np


class SensorRecorder:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(exist_ok=True, parents=True)
        self.exposures = []
        self.last = {}
        self.live = (self.folder.parent/'station-request.json').is_file()
        self.pool = ThreadPoolExecutor(1)
        self.work = []

    def tap(self, imager):
        capture = imager.capture
        def observe(data, camera='head'):
            frame = capture(data, camera)
            t = getattr(frame,'timestamp',None)
            t = float(data.time) if t is None else float(t)
            if self.last.get(camera)!=t:
                self.last[camera]=t
                i=len(self.exposures)
                row={'camera':camera,'t':t,'name':frame.name,'fovy':frame.fovy,'rgb':f'{camera}-{i:05d}.png'}
                if frame.depth is not None:row['depth']=f'{camera}-{i:05d}-depth.npy'
                if len(self.work)>=4:self.work.pop(0).result()
                self.work.append(self.pool.submit(self._save,row,frame.rgb.copy(),
                                                   frame.depth.copy() if frame.depth is not None else None))
                self.exposures.append(row)
            return frame
        imager.capture=observe

    def _save(self, row, rgb, depth):
        if not cv2.imwrite(str(self.folder/row['rgb']),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),
                           [cv2.IMWRITE_PNG_COMPRESSION,1]):
            raise IOError('Camera exposure could not be recorded')
        if self.live and row['camera']=='head':
            tmp=self.folder.parent/'live-head.partial.jpg'
            if cv2.imwrite(str(tmp),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),[cv2.IMWRITE_JPEG_QUALITY,85]):
                tmp.replace(self.folder.parent/'live-head.jpg')
        row['rgb_sha256']=sha256(np.ascontiguousarray(rgb).tobytes()).hexdigest()
        if depth is not None:
            # Save the exact float image in millimetre-quantized or missing bins as supplied.
            np.savez_compressed(self.folder/(row['depth']+'.npz'),depth=depth)
            row['depth'] += '.npz'
            row['depth_sha256']=sha256(np.ascontiguousarray(depth).tobytes()).hexdigest()

    def close(self):
        self.pool.shutdown(wait=True)
        for item in self.work:item.result()
        (self.folder/'exposures.json').write_text(json.dumps(self.exposures,indent=2)+'\n')

    def movie(self, seconds, trajectory_sha):
        import imageio_ffmpeg
        head=[row for row in self.exposures if row['camera']=='head']
        if not head:return
        root=self.folder.parent
        times=np.array([x['t'] for x in head])
        fps=25
        samples=max(1,round(seconds*fps))
        idx=(np.searchsorted(times,np.arange(samples)/fps,side='right')-1).clip(0,len(times)-1)
        first=cv2.imread(str(self.folder/head[0]['rgb']))
        height,width=first.shape[:2]
        temp=root/'policy-head.partial.mp4'
        sink=imageio_ffmpeg.write_frames(str(temp),(width,height),fps=fps,codec='libx264',pix_fmt_in='rgb24',
            pix_fmt_out='yuv420p',macro_block_size=1,quality=None,output_params=['-threads','1','-preset','veryfast','-crf','16','-movflags','+faststart'])
        sink.send(None)
        prev=-1
        try:
            for i in idx:
                if i!=prev:
                    img=cv2.cvtColor(cv2.imread(str(self.folder/head[i]['rgb'])),cv2.COLOR_BGR2RGB)
                    prev=i
                sink.send(img)
        finally:sink.close()
        out=root/'policy-head.mp4';temp.replace(out)
        meta={'camera':'G1 head RGB inputs','trajectory_sha256':trajectory_sha,'sha256':sha256(out.read_bytes()).hexdigest(),
              'duration_s':samples/fps,'frames':samples,'fps':fps,'unique_head_exposures':len(head),
              'method':'Each frame displays the last actual head RGB exposure received by the controller at that simulated time. PNGs preserve the original pixels.'}
        temp=root/'policy-head.partial.json'
        temp.write_text(json.dumps(meta,indent=2)+'\n');temp.replace(root/'policy-head.json')
