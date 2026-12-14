"""Check local evidence and existing recordings without re-encoding or modifying them."""
from pathlib import Path
from .job import STORE,read,save,sha,utc
from .replay import CAMERAS
from concurrent.futures import ThreadPoolExecutor
import argparse,hashlib,numpy as np
def check(folder):
    meta=read(folder/'movies.json')
    state=read(folder/'state.json')
    assert state['state'] in ('review','stopped','error')
    assert set(meta['views'])==set(CAMERAS)
    assert sha(folder/'trajectory.npz')==meta['trajectory_sha256']
    config=read(folder/'order.json')
    assert config['hardware'] is False
    assert sha(folder/'scene.xml')==config['scene_sha']
    with np.load(folder/'trajectory.npz') as f:
        assert len(f['qpos'])==len(f['time'])==meta['frames']
        assert np.max(np.abs(f['time']-np.arange(len(f['time']))/meta['fps']))<.001
    with np.load(folder/'bus.npz') as f:
        steps=len(f['ctrl'])
        assert steps==len(f['sensors']) and np.isfinite(f['ctrl']).all()
        assert abs(steps*.001-meta['duration'])<=.041
    for cam,digest in meta['views'].items():
        assert sha(folder/'movies'/(cam+'.mp4'))==digest
    blender=folder/'blender_audit.json'
    out=dict(run=folder.name,frames=meta['frames'],fps=meta['fps'],views=len(meta['views']),
             steps=steps,index=sha(folder/'movies.json'),state=state['state'])
    if blender.exists():
        out['blender_frames_checked']=len(read(blender))
        out['max_origin_error_m']=max(row['max_error_m'] for row in read(blender))
        assert out['max_origin_error_m']<.00001
    return out

if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('report',type=Path,help='A numerical development report')
    a.add_argument('output',type=Path)
    args=a.parse_args()
    report=read(args.report)
    cases=list(report['other_trials'])
    for exp in report['studies'].values():cases.extend(exp['rows'])
    folders={STORE/row['run'] for row in cases}
    assert len(folders)==len(cases)
    with ThreadPoolExecutor(4) as pool:entries=list(pool.map(check,sorted(folders)))
    result=dict(time=utc(),trials=len(entries),camera_files=sum(d['views'] for d in entries),
                blender_checks=sum('max_origin_error_m' in d for d in entries),runs=entries)
    print('Verified',result['trials'],'trials,',result['camera_files'],'camera files,',result['blender_checks'],'Blender audits')
    save(args.output,result)
