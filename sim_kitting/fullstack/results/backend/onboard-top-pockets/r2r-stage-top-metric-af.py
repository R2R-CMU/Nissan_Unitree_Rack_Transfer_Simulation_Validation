from pathlib import Path
import shutil
base=Path.home()/'.local/share/reel-to-real';s=base/'onboard-frozen-top-look-hatch-ae';d=base/'onboard-frozen-top-look-hatch-af'
if d.exists():raise RuntimeError('Immutable source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=d/'sim_kitting/fullstack'
code=Path('/tmp/r2r_onboard_wrist_seat.py').read_text();metric=code[code.index('LABEL_GRID ='):code.index('class WristPairReader')]
p=fs/'onboard_top_empty.py';t=p.read_text();t=t.replace('from .onboard_tracked_serial import TrackedSerial','from .onboard_labels import _faces, _face_corners')
marker='class TopInspection:'
metric+='''class HeadSerial:
    def __init__(self):
        self.reader=PrintedPartReader()
    def locate(self,frame,eye,eye_rotation,family,unit,goal,R):
        if frame.depth is None:return None
        corners,ids,_=self.reader.detector.detectMarkers(frame.rgb)
        if ids is None:return None
        geom={400+5*(int(unit[-2:])-1)+k:_face_corners(f) for k,f in enumerate(_faces(family))}
        obs={int(k):q.reshape(4,2) for k,q in zip(ids.flat,corners)}
        fit=optical_fit(obs,geom,frame.depth,frame.intrinsics(),distance=(.28,3.))
        if fit is None:return None
        return eye+eye_rotation@OPTICAL_FROM_GL@fit[1], eye_rotation@OPTICAL_FROM_GL@fit[0]


'''
t=t.replace(marker,metric+marker).replace('self.reader=TrackedSerial();','self.reader=HeadSerial();self.hold_until=-np.inf;self.hold=None;')
t=t.replace('seen=[float(mm),float(deg),float(gap)]','''seen=[float(mm),float(deg),float(gap)]
                if self.hold is None or p.clock>self.hold_until:
                    self.hold=p.data.qpos[p.qadr[self.axes]].copy()
                self.hold_until=p.clock+.24''')
t=t.replace('target=self.nominal if self.outcome is None else np.zeros(3)','target=self.nominal if self.outcome is None else np.zeros(3)\n                if self.outcome is None and self.hold is not None and p.clock<self.hold_until:target=self.hold')
p.write_text(t)
