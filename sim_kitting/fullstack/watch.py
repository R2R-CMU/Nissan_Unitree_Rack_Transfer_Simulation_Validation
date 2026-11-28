"""Serve the GPU workstation's recordings and live cameras on its Tailscale IP."""
import argparse
from collections import Counter, deque
import ipaddress
import json
from pathlib import Path
import re
import socket
import threading
import time
from urllib.parse import urlsplit

from sim_kitting.operator_ui.server import Handler, ThreadingHTTPServer, STATIC, FILES, WALK_REPLAY, encoded
from .camera_feed import VIEWS, write_json
from .recordings import library

ACTIVE={'starting','running','pausing','paused','stopping'}
ROOT=Path(__file__).resolve().parents[2]


class WatchStation:
    def __init__(self, directory):
        self.directory=directory
        directory.mkdir(parents=True,exist_ok=True)
        self.lock=threading.Lock()
        self.subscriptions=Counter()
        self.recent=None
        self.scanned=0.
        self.last_eye=None
        self.delivery_run=None
        self.delivered={}

    def snapshot(self):
        with self.lock:
            now=time.monotonic()
            if now-self.scanned>.4 or self.recent is None:
                candidates=list(self.directory.glob('*/watch-state.json'))
                self.recent=max(candidates,key=lambda f: f.stat().st_mtime,default=None)
                self.scanned=now
            file=self.recent
        data=json.loads(file.read_bytes()) if file else dict(status='idle',phase='ready',seconds=0.)
        if data['status'] in ACTIVE and time.time()-data.get('updated_at',data.get('started_at',0))>120:
            from .interactive_budget import live_orders_active
            if live_orders_active():return dict(data,spectator=True,camera_protocol=2,cameras={},backends=[],gaits={},views={})
            data.update(status='error',reason='The live worker stopped reporting.')
        if file and data['status'] not in ACTIVE:
            manifest=file.parent/'recordings/film-views.json'
            if manifest.is_file():
                data.update(render='ready', film=f"/api/whole-body/video/{file.parent.name}/grip", multiple_views=True)
        return dict(data,spectator=True,camera_protocol=2,cameras={},backends=[],gaits={},views={})

    def request(self,run,view,delta):
        with self.lock:
            key=(run,view)
            self.subscriptions[key]+=delta
            if self.subscriptions[key]<=0: self.subscriptions.pop(key,None)
            # The last heartbeat expires on the renderer if the watch service stops.
            views=[v for (r,v) in self.subscriptions if run==r and v!='eye']
            write_json(self.directory/run/'view-watch.json',dict(updated=time.time(),views=views))

    def delivered_frame(self,run,view,stamp):
        with self.lock:
            if self.delivery_run!=run:
                self.delivery_run=run
                self.delivered.clear()
            history=self.delivered.setdefault(view,deque(maxlen=120))
            if history and history[-1][1]>=stamp:return
            now=time.monotonic()
            history.append((now,stamp))
            while len(history)>2 and now-history[0][0]>4:history.popleft()

    def delivery(self,run):
        with self.lock:
            if self.delivery_run!=run:return {}
            return {view:dict(sim_s=frames[-1][1],
                              received_fps=round((len(frames)-1)/max(frames[-1][0]-frames[0][0],.001),1))
                    for view,frames in self.delivered.items() if len(frames)>1}

    def frame(self,run,view):
        folder=self.directory/run
        try:
            if view=='eye':
                with (folder/'eye/frames.jsonl').open('rb') as f:
                    f.seek(0,2)
                    pos=max(0,f.tell()-2048)
                    f.seek(pos)
                    rows=f.read().splitlines()
                    record=json.loads(rows[-1])
                name=record['file']
                if not re.fullmatch(r'[0-9]{7}\.jpg',name):return None
                return name, record['t'], (folder/'eye'/name).read_bytes()
            meta=json.loads((folder/f'live-watch-{view}.json').read_bytes())
            if meta.get('view')!=view:return None
            name=meta['file']
            if '/' in name or not name.endswith('.jpg'):return None
            return name,meta['sim_s'],(folder/name).read_bytes()
        except (FileNotFoundError,IndexError,KeyError,ValueError):return None


class WatchHandler(Handler):
    def parse_request(self):
        # The parent operator station restricts workspace hosts to localhost.
        from http.server import BaseHTTPRequestHandler
        if not BaseHTTPRequestHandler.parse_request(self):return False
        address,port=self.server.server_address
        if self.headers.get('Host','').lower()!=f'{address}:{port}':
            self.send(403,'text/plain',b'Use the Tailscale watch address.')
            return False
        return True

    def do_POST(self):
        self.send(403,'application/json',encoded({'error':'This is the team watch station.'}))

    def stream(self,run,view):
        station=getattr(self.server,'watch_feeds',self.server.whole_body)
        state=station.snapshot()
        if state.get('id')!=run or state['status'] not in ACTIVE:
            return self.send(404,'text/plain',b'Live order ended')
        self.send_response(200)
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        self.connection.settimeout(4.)
        last=None;heartbeat=0.
        station.request(run,view,1)
        try:
            while True:
                now=time.monotonic()
                if now-heartbeat>3:
                    heartbeat=now
                    state=station.snapshot()
                    if state.get('id')!=run or state['status'] not in ACTIVE:break
                    station.request(run,view,0)
                    import select
                    if select.select([self.connection],[],[],0)[0] and not self.connection.recv(1,socket.MSG_PEEK):break
                frame=station.frame(run,view)
                if frame and frame[0]!=last:
                    last,stamp,jpg=frame
                    self.wfile.write(f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpg)}\r\nX-Sim-Seconds: {stamp}\r\n\r\n'.encode()+jpg+b'\r\n')
                    station.delivered_frame(run,view,stamp)
                else:time.sleep(.015)
            self.wfile.write(b'--frame--\r\n')
        except (ConnectionError,TimeoutError):pass
        finally:station.request(run,view,-1)

    def do_GET(self):
        path=urlsplit(self.path).path
        if path in ('/','/watch','/whole-body'):
            return self.send(200,'text/html; charset=utf-8',(STATIC/'whole-body.html').read_bytes())
        if path in ('/whole-body.js','/whole-body.css'):
            name,mime=FILES[path];return self.send(200,mime,(STATIC/name).read_bytes())
        if path=='/api/whole-body':
            return self.send(200,'application/json',encoded(self.server.whole_body.snapshot()))
        if path=='/api/whole-body/recordings':
            rows=library(self.server.whole_body.directory,WALK_REPLAY.parent)
            keys=('encoded_seconds','frames','frame_rate','plan_size','placed_at_end_of_run','final_phase','playback_speed')
            for row in rows:row['manifest']={k:row['manifest'].get(k) for k in keys}
            return self.send(200,'application/json',encoded(rows))
        if match:=re.fullmatch(r'/api/whole-body/watch/([a-f0-9]{32})/([a-z]+)',path):
            if match[2] in VIEWS:return self.stream(match[1],match[2])
        if path in ('/api/health','/api/whole-body/recording','/api/whole-body/results','/favicon.ico') or self.is_media(path):
            return super().do_GET()
        self.send(404,'text/plain',b'Unknown watch resource')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bind',required=True)
    p.add_argument('--port',type=int,default=8770);p.add_argument('--runs',type=Path,default=ROOT/'.operator-runs')
    a=p.parse_args()
    if ipaddress.ip_address(a.bind) not in ipaddress.ip_network('100.64.0.0/10'):
        p.error('Bind to the workstation Tailscale IPv4 address.')
    server=ThreadingHTTPServer((a.bind,a.port),WatchHandler)
    server.console=None
    server.whole_body=WatchStation(a.runs)
    server.serve_forever()

if __name__=='__main__':main()
