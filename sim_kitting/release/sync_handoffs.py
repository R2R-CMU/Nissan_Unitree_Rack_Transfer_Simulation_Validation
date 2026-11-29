"""Publish the two portable simulator packages, indexed by SHA-256. Run on the Mac."""
import csv
import fcntl
import gzip
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import stat
import subprocess
import sys
import tempfile
from zipfile import ZipFile

try:
    from . import sync_station_logs as gh
except ImportError:
    import sync_station_logs as gh

PROJECT = Path(__file__).resolve().parents[2]
STORE = Path.home() / '.local/share/r2r-handoff-publication'
PDF = 'output/pdf/G1-whole-rack-simulation-review.pdf'
PACKAGES = ('deliverables/Reel-to-Real Factory Simulator.zip',
            'deliverables/Reel-to-Real Whole-Body Factory Simulator.zip')
# These original, reviewed handoffs predate the continuous public source archive.
REVIEWED_ZIPS = {
    'ae794d128d4411b8e8598ca0eb0c710ecc10900fffe41b977ada24301e7072b0',
    '3ae3dda74846f2d0ad28a4e7d19917b24bbcc7bb58b79324aee410f40b594263',
}
WALK_LICENSE = 'sim_kitting/locomotion/LICENSE'
HAND_LICENSE = 'sim_kitting/demonstrations/hand_tracking/LICENSE'
MODEL_RIGHTS = {
    'db0898ae717b76b075d9bf563af315b29562e11f8df5027a1ef07b02bef6d81c': HAND_LICENSE,
    '78ff51c38496b7fc8b8ebdb6cc8c1abb02fa6c38427c6848254cdaba57fcce7c': HAND_LICENSE,
    'f052bb4bdea16506c3f9a02e17ec28b3a5eecf72cd9f75907bec586741f14eb0': WALK_LICENSE,
    'ff62e09dfee9d4aec7e94eca357ef1944f1d26a43b0c92b9ce9caff4d5dcd569': 'sim_kitting/fullstack/results/backend/inference/UNITREE-LICENSE',
}
BSD = 'aef6394ba1597725a68308167324e675f562e6606027404deb1b9da254c2b9c1'
LICENSE_HASHES = {WALK_LICENSE: BSD, 'sim_kitting/fullstack/results/backend/inference/UNITREE-LICENSE': BSD,
                  HAND_LICENSE: '58d1e17ffe5109a7ae296caafcadfdbe6a7d176f0bc4ab01e12a689b0499d8bd',
                  'robot/groot/vendor/xr_teleoperate/LICENSE': '63762ccebdb836cf2bae6b1ae0de526e7499dbf45e554c790ebc45942cce3e36'}
WEIGHT_EXTENSIONS = {'.onnx','.pt','.pth','.safetensors','.ckpt','.tflite','.engine','.plan','.bin','.pkl','.pickle'}
MOVIES = {'.mp4','.mov','.m4v','.webm','.mkv','.avi'}
SCAFFOLD = {'START HERE.txt','CONTENTS.sha256'}


def git_blob(data):
    return hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()


def audit_zip(file, digest, catalog_hashes, public_tree, previous):
    reviewed = digest in REVIEWED_ZIPS
    inventory, movies, notices = {}, {}, set()
    with ZipFile(file) as archive:
        for info in archive.infolist():
            path = PurePosixPath(info.filename)
            if (path.is_absolute() or '..' in path.parts or '\\' in info.filename or
                    not path.parts or path.parts[0] != 'Reel-to-Real' or
                    stat.S_ISLNK(info.external_attr >> 16)):
                raise ValueError(f'Unexpected ZIP entry: {info.filename}')
            if info.is_dir():
                continue
            name = '/'.join(path.parts[1:])
            if name in inventory or (name not in SCAFFOLD and not name.startswith(('sim_kitting/', 'robot/groot/vendor/xr_teleoperate/'))):
                raise ValueError(f'Unexpected or duplicate package member: {name}')
            data = archive.read(info)
            sha = hashlib.sha256(data).hexdigest()
            inventory[name] = sha
            if path.suffix.lower() in MOVIES:
                if sha not in catalog_hashes:
                    raise ValueError(f'Publish and verify this movie in the recording catalog first: {name}')
                movies[name] = sha
            elif path.suffix.lower() in WEIGHT_EXTENSIONS or 'weights' in path.name.lower():
                if sha not in MODEL_RIGHTS:
                    raise ValueError(f'Review redistribution rights for the new checkpoint: {name}')
                notices.add(MODEL_RIGHTS[sha])
            elif not reviewed and previous.get(name) != sha and (
                    name.startswith(('robot/groot/vendor/', 'sim_kitting/demonstrations/hand_tracking/'))
                    or name != 'CONTENTS.sha256' and public_tree.get(name) != git_blob(data)):
                # Vendor changes need redistribution review even when a git tree contains them.
                raise ValueError(f'Member has no reviewed or public source at this path: {name}')
            if name in SCAFFOLD or path.suffix.lower() in gh.TEXT:
                gh.guarded_credentials(data)
            if name == 'CONTENTS.sha256':
                declared = dict((n, h) for h, n in (line.split('  ',1) for line in data.decode().splitlines()))
        if not SCAFFOLD.issubset(inventory) or declared != {n:h for n,h in inventory.items() if n not in SCAFFOLD}:
            raise ValueError(f'Package CONTENTS.sha256 does not match every member: {file.name}')
        if any(name.startswith('robot/groot/vendor/') for name in inventory):
            notices.add('robot/groot/vendor/xr_teleoperate/LICENSE')
        for path in notices:
            if inventory.get(path) != LICENSE_HASHES[path]:
                raise ValueError(f'Expected upstream redistribution notice missing or changed: {path}')
    return inventory, movies


def api(env, route):
    return json.loads(gh.output(['gh','api',route],env=env))


def release_snapshot(env, tag, manifest, assets, source_commit):
    rel = gh.release_info(tag, env)
    if not rel:
        notes = ('Portable simulator packages and their SHA-256 checksums. Read handoff.json to locate '
                 'each original binary and the corresponding simulation review PDF. The release preserves '
                 'the simulations as they were packaged for handoff.')
        gh.run(['gh','release','create',tag,'--repo',gh.REPOSITORY,'--target',source_commit,'--draft',
                '--title','Factory simulator handoff · '+tag.rsplit('-',1)[-1], '--notes',notes],env=env)
        rel = gh.await_release(tag,env)
    identifier,draft = rel
    with tempfile.TemporaryDirectory(dir=STORE) as name:
        stage = Path(name)
        (stage/'assets').mkdir()
        for asset, path in assets.items():
            os.link(path,stage/'assets'/asset)
        (stage/'assets/handoff.json').write_text(json.dumps(manifest,indent=2)+'\n')
        lines = [f'{item["sha256"]}  {item["asset"]}' for item in manifest['packages']]
        lines.append(f'{manifest["review"]["sha256"]}  {Path(PDF).name}')
        (stage/'assets/SHA256SUMS.txt').write_text('\n'.join(lines)+'\n')
        remote = gh.assets_for(identifier,env)
        approved = {item['asset']:item['sha256'] for item in manifest['packages']}
        entries=[]
        for p in sorted((stage/'assets').iterdir()):
            entry={'name':p.name,'sha256':gh.file_hash(p),'bytes':p.stat().st_size}; entries.append(entry)
            if p.name in approved and entry['sha256'] != approved[p.name]:
                raise RuntimeError(f'Package changed after audit: {p.name}')
            if not gh.verified(entry,remote.get(p.name),env):
                if not draft:
                    raise RuntimeError(f'Published immutable release is missing {p.name}')
                gh.upload_one(stage,tag,entry,env,remote,identifier)
        remote=gh.assets_for(identifier,env)
        if set(remote)!={r['name'] for r in entries} or not all(gh.verified(r,remote.get(r['name']),env) for r in entries):
            raise RuntimeError('GitHub asset verification failed')
    if draft:
        gh.run(['gh','api','--method','PATCH',f'repos/{gh.REPOSITORY}/releases/{identifier}',
                '-F','draft=false','-f','make_latest=false','--silent'],env=env)
    rel=api(env,f'repos/{gh.REPOSITORY}/releases/{identifier}')
    if rel['draft'] or rel['author']['login']!=gh.ACTOR:
        raise RuntimeError('Unexpected public release state or author')
    return rel['html_url'], entries


def publish():
    env=gh.github_env()
    source=STORE/'incoming'
    inputs={name:source/Path(name).name for name in (*PACKAGES,PDF)}
    hashes={name:gh.file_hash(p) for name,p in inputs.items()}
    key=hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest()[:20]
    tag='simulator-handoff-'+key
    state_path=STORE/'verified.json'
    history=json.loads(state_path.read_text()) if state_path.is_file() else {}
    original_tags = history.get('originals',{}).copy()
    existing = gh.release_info(tag, env)
    if existing and not existing[1]:
        # Recover the original bundle locations even if the local receipt was lost.
        rel = api(env,f'repos/{gh.REPOSITORY}/releases/{existing[0]}')
        if rel['author']['login'] != gh.ACTOR:
            raise RuntimeError('Unexpected published handoff author')
        remote = gh.assets_for(existing[0],env)
        entry = remote.get('handoff.json')
        if not entry:
            raise RuntimeError('Published handoff manifest is missing')
        text = gh.output(['gh','api','-H','Accept: application/octet-stream',
                          f'repos/{gh.REPOSITORY}/releases/assets/{entry[3]}'],env=env)
        receipt = json.loads(text)
        for package in receipt['packages']:
            prefix = f'https://github.com/{gh.REPOSITORY}/releases/download/'
            url = package['url']
            if not url.startswith(prefix) or package['sha256'] != hashes.get(package['path']):
                raise RuntimeError('Published manifest does not match the local packages')
            origin, asset = url[len(prefix):].split('/')
            original_tags[package['sha256']] = origin
            original = gh.release_info(origin,env)
            if not original or original[1]:
                raise RuntimeError('Referenced handoff release is unavailable')
            source_assets = remote if origin == tag else gh.assets_for(original[0],env)
            if not gh.verified({'name':asset, **{k:package[k] for k in ('bytes','sha256')}},
                               source_assets.get(asset),env):
                raise RuntimeError('Published ZIP is missing: '+asset)
        if history.get('tag')==tag and history.get('verified_assets'):
            entries = history['verified_assets']
            if set(remote)!={e['name'] for e in entries} or not all(
                    gh.verified(e,remote.get(e['name']),env) for e in entries):
                raise RuntimeError('Public handoff assets are incomplete')
            print('Verified existing handoff',rel['html_url']);return
    base='repos/'+gh.REPOSITORY
    pdf_commit=api(env,f'{base}/commits?path={PDF}&per_page=1')[0]['sha']
    pdf_blob=api(env,f'{base}/contents/{PDF}?ref={pdf_commit}')['sha']
    if pdf_blob!=git_blob(inputs[PDF].read_bytes()):
        raise RuntimeError('Publish this exact review PDF to main with sync_workspace before the handoff')
    checkout=Path.home()/'.local/share/r2r-recording-publication/validation/recordings/catalog.csv.gz'
    with gzip.open(checkout,'rt') as f:
        catalog={r['sha256'] for r in csv.DictReader(f)}
    public_tree={}
    if any(hashes[n] not in REVIEWED_ZIPS for n in PACKAGES):
        tree=api(env,base+'/git/trees/main?recursive=1')
        public_tree={o['path']:o['sha'] for o in tree['tree'] if o['type']=='blob'}
    # Reuse previously verified ZIPs in-place across releases.
    prior=original_tags; inventories={}; assets={}; packages=[]
    for name in PACKAGES:
        sha=hashes[name]; asset=inputs[name].name.replace(' ','-')
        inventory,movies=audit_zip(inputs[name],sha,catalog,public_tree,history.get('members',{}).get(name,{}))
        inventories[name]=inventory
        original=prior.get(sha,tag)
        if original==tag:
            assets[asset]=inputs[name]
        else:
            archived=api(env,base+'/releases/tags/'+original)
            source_asset=gh.assets_for(archived['id'],env).get(asset)
            if archived['draft'] or not gh.verified({'name':asset,'sha256':sha,'bytes':inputs[name].stat().st_size},source_asset,env):
                raise RuntimeError('Earlier binary could not be verified: '+asset)
        packages.append({'path':name,'asset':asset,'bytes':inputs[name].stat().st_size,'sha256':sha,
                         'url':f'https://github.com/{gh.REPOSITORY}/releases/download/{original}/{asset}',
                         'members':len(inventory),'recordings_in_catalog':movies})
        prior[sha]=original
    review={'path':PDF,'bytes':inputs[PDF].stat().st_size,'sha256':hashes[PDF],
            'github_blob':pdf_blob,'url':f'https://github.com/{gh.REPOSITORY}/blob/{pdf_commit}/{PDF}'}
    manifest={'packages':packages,'review':review,'recording_catalog':f'https://github.com/{gh.REPOSITORY}/tree/codex/recordings/validation/recordings',
              'upstream_notices':dict(MODEL_RIGHTS)}
    url, entries=release_snapshot(env,tag,manifest,assets,pdf_commit)
    gh.save(state_path,{'tag':tag,'originals':prior,'members':inventories,'url':url,'verified_assets':entries})
    print('Verified',url,flush=True)


def main():
    if sys.platform=='darwin':
        remote='.local/share/r2r-handoff-publication'
        gh.run(['ssh','-o','BatchMode=yes','R2R-5090','mkdir','-p',remote+'/incoming',remote+'/tools'])
        files=[PROJECT/n for n in (*PACKAGES,PDF)]
        gh.run(['rsync','-at','--partial',*files,'R2R-5090:'+remote+'/incoming/'])
        gh.run(['rsync','-at',Path(__file__),Path(gh.__file__),'R2R-5090:'+remote+'/tools/'])
        gh.run(['ssh','-o','BatchMode=yes','R2R-5090','nice','-n','15','ionice','-c','3',
                'python3','-u',remote+'/tools/sync_handoffs.py'])
    else:
        STORE.mkdir(parents=True,exist_ok=True)
        with (STORE/'publish.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            publish()


if __name__=='__main__':
    main()
