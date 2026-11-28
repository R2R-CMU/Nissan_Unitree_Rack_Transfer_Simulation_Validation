"""Render and verify the seven synchronized camera films for measured onboard trials."""
import argparse
import fcntl
import hashlib
from pathlib import Path
import subprocess
import time

from .onboard_portal import film, read, render, write

def checksum(path):
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            digest.update(block)
    return digest.hexdigest()


def verify(folder):
    score=read(folder/'onboard-score.json')
    manifest,directory=film(folder)
    if not directory:
        raise ValueError('Missing angles or invalid file size.')
    for key,name in [('scene_sha256','scene.xml'),('trajectory_sha256','trajectory.npz')]:
        if checksum(folder/name)!=manifest.get(key):
            raise ValueError(f'Replay source differs for {name}.')
    if manifest['trajectory_sha256']!=score['provenance']['trajectory_sha256']:
        raise ValueError('Scoring and video used different trajectories.')
    rate=manifest['frame_rate']
    if abs(manifest['encoded_seconds']-score['sim_seconds'])>1/rate+.002 or abs(manifest['sampled_sim_time'][-1]-score['sim_seconds'])>.002:
        raise ValueError('Video does not cover the terminal trial state.')
    for view,meta in manifest['views'].items():
        actual=directory/meta['file']
        if checksum(actual)!=meta['sha256'] or meta['frames']!=manifest['frames']:
            raise ValueError(f'Video verification failed for {view}.')
    flags=dict(trace_sha256=manifest['trajectory_sha256'],scene_sha256=manifest['scene_sha256'],
               sha256={k:v['sha256'] for k,v in manifest['views'].items()},fps=rate,
               last_sim_s=manifest['sampled_sim_time'][-1],encoded_s=manifest['encoded_seconds'],frames=manifest['frames'])
    flags['finite_marker_planes']=True
    flags['workpiece_tag_textures']=manifest.get('workpiece_tag_textures',False)
    flags['controller_confirmation_counter']=manifest.get('controller_confirmation_counter',False)
    write(directory/'film-verified.json',flags)
    return flags


def render_all(root,cohort,blender,limit,exclude=(),idle=0,reuse_scene=False,prefer=None):
    idle_since=time.monotonic()
    scene_cache={} if reuse_scene else None
    while True:
        scores=[(p.parent,read(p)) for p in root.glob('*/onboard-score.json')]
        scores=[(p,s) for p,s in scores if s and (not cohort or s.get('cohort')==cohort) and s.get('cohort') not in exclude]
        def priority(item):
            folder,score=item
            unaided=sum(o['accepted'] and not o['operator_intervention'] for o in score['by_order'])
            shipment=score['kind']=='shipment'
            return (not (shipment or unaided),-unaided,-score['accepted'],not shipment,
                    bool(prefer) and score.get('cohort')!=prefer,
                    -(folder/'onboard-score.json').stat().st_mtime)
        work=0;done=0
        for folder,score in sorted(scores,key=priority):
            if verified(folder,score):
                done+=1;continue
            retry_file=folder/'.onboard-film-error.json'
            retry=read(retry_file)
            if retry.get('next_attempt',0)>time.time():
                continue
            if (folder/'station-request.json').exists():
                status=read(root/'.station.json')
                if status.get('slug')==folder.name and status.get('status') in ('queued','running','rendering'):
                    continue
            with (folder/'.onboard-film.lock').open('a+') as lock:
                try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:continue
                if verified(folder,score):done+=1;continue
                print('Exporting',folder.name,flush=True)
                try:
                    if not current(film(folder)[0],score):
                        render(folder,blender,True,scene_cache)
                    proof=verify(folder)
                except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as exc:
                    attempts=retry.get('attempts',0)+1
                    write(retry_file,{'attempts':attempts,'next_attempt':time.time()+min(attempts*60,900),'error':str(exc)})
                    print('Renderer will retry',folder.name,str(exc),flush=True)
                    continue
                retry_file.unlink(missing_ok=True)
                print('Verified',folder.name,proof['frames'],'frames/view',flush=True)
                work+=1
                break
        if limit and done>=limit:return
        if work or done<len(scores):idle_since=time.monotonic()
        if idle and time.monotonic()-idle_since>=idle:return
        if not work:time.sleep(4)


def current(meta,score):
    return meta.get('workpiece_tag_textures') is True and (not score.get('accepted') or meta.get('controller_confirmation_counter') is True)


def verified(folder,score):
    return any(current(read(folder/subdir/'film-verified.json'),score)
               for subdir in ('recordings-final','recordings'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path);p.add_argument('--cohort');p.add_argument('--exclude',nargs='*',default=[])
    p.add_argument('--expected',type=int,default=0);p.add_argument('--idle-exit-seconds',type=int,default=0)
    p.add_argument('--blender',required=True)
    p.add_argument('--reuse-scene',action='store_true',help='Run with the Blender interpreter to reuse an identical rack and camera rig.')
    p.add_argument('--prefer-cohort',help='Prioritize this cohort within equal shipment and placement outcomes.')
    args=p.parse_args()
    if not args.expected and not args.idle_exit_seconds:p.error('Set an expected total or an idle deadline.')
    render_all(args.root,args.cohort,args.blender,args.expected,args.exclude,args.idle_exit_seconds,args.reuse_scene,args.prefer_cohort)
