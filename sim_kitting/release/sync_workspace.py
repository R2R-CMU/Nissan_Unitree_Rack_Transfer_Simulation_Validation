"""Publish the simulator source and local evidence from an isolated Git checkout."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import urllib.request

from sim_kitting.release.package import PROJECT, source_files

REMOTE = 'https://github.com/R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation'
ACCOUNT = 'BillyChern'
EMAIL = '117333756+BillyChern@users.noreply.github.com'
VIDEOS = {'.mp4','.m4v','.mov','.mkv','.webm','.avi','.mpeg','.mpg','.ogv','.mts','.m2ts','.wmv'}


def git(repo,*args,stdout=None):
    return subprocess.run(['git','-C',str(repo),*args],check=True,stdout=stdout)


def read_git(repo,*args):
    return git(repo,*args,stdout=subprocess.PIPE).stdout.decode().strip()


def verify_account(repo):
    remote = read_git(repo,'remote','get-url','--push','origin')
    if remote.removesuffix('.git')!=REMOTE:
        raise ValueError('Wrong GitHub repository')
    result = subprocess.run(['git','-C',str(repo),'credential','fill'],
                            input=f'protocol=https\nhost=github.com\nusername={ACCOUNT}\n\n',text=True,
                            capture_output=True,env={**os.environ,'GIT_TERMINAL_PROMPT':'0'},check=True)
    login = dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
    headers={'Authorization':'Bearer '+login['password'],'User-Agent':'Reel-to-Real-validation-sync'}
    def github(route):
        with urllib.request.urlopen(urllib.request.Request('https://api.github.com/'+route,headers=headers),timeout=30) as r:
            return json.load(r)
    if github('user')['login']!=ACCOUNT or not github('repos/'+REMOTE.split('github.com/')[1])['permissions']['push']:
        raise RuntimeError('BillyChern write access is required')
    git(repo,'config','user.name',ACCOUNT)
    git(repo,'config','user.email',EMAIL)
    git(repo,'config','credential.https://github.com.username',ACCOUNT)


def digest(file):
    h=hashlib.sha256()
    with file.open('rb') as stream:
        for block in iter(lambda:stream.read(2**20),b''):
            h.update(block)
    return h.hexdigest()


def sync(repo):
    repo=repo.resolve()
    if not (repo/'.git').is_dir() or read_git(repo,'branch','--show-current')!='main':
        raise ValueError('Use the dedicated validation repository checkout on main')
    with (repo/'.git/workspace-publication.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        publish(repo)


def publish(repo):
    verify_account(repo)
    if read_git(repo,'status','--porcelain'):
        raise RuntimeError('The publication checkout contains uncommitted work')
    git(repo,'pull','--ff-only','origin','main')
    receipt=repo/'.git/workspace-snapshot.json'
    old=json.loads(receipt.read_text()) if receipt.is_file() else {}
    files=source_files()
    review = PROJECT / 'output/pdf/G1-whole-rack-simulation-review.pdf'
    if review.is_file() and not review.is_symlink():
        files[review.relative_to(PROJECT).as_posix()] = review
    # MuJoCo also writes diagnostics in the working directory of the launcher.
    workspace_log = PROJECT / 'MUJOCO_LOG.TXT'
    if workspace_log.is_file() and not workspace_log.is_symlink():
        files[workspace_log.name] = workspace_log
    for extra in (PROJECT/'sim_kitting').rglob('MUJOCO_LOG.TXT'):
        if not any(p.startswith('.') for p in extra.relative_to(PROJECT).parts):
            files[str(extra.relative_to(PROJECT))]=extra
    snapshot={}
    changed=[]
    for key,file in sorted(files.items()):
        if file.suffix.lower() in VIDEOS or file.is_symlink():
            continue
        sha=digest(file)
        snapshot[key]=sha
        if old.get(key)==sha:
            continue
        target=repo/key
        if target.exists():
            prior=digest(target)
            if prior==sha:
                continue
            if prior!=old.get(key):
                raise ValueError(f'Reconcile collaborator and workspace changes in {key}')
        changed.append(key)
    # A missing source can be a transient collection gap. Preserve its archived evidence.
    # Running experiments append to their traces during collection. Validate
    # the whole set before changing any file in the publication checkout.
    with tempfile.TemporaryDirectory(dir=repo/'.git') as staging:
        for key in changed:
            staged=Path(staging)/key
            staged.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(files[key],staged)
            if digest(staged)!=snapshot[key]:
                raise RuntimeError(f'{key} changed during collection. Retry the snapshot.')
        for key in changed:
            target=repo/key
            target.parent.mkdir(parents=True,exist_ok=True)
            (Path(staging)/key).replace(target)
    for evidence,msg in [(False,'Publish G1 rack-transfer simulator, control stack and operator console'),
                         (True,'Archive local validation runs and experimental evidence')]:
        paths=[k for k in changed if ('/results/' in k or '/media/' in k or Path(k).suffix in ('.log','.jsonl') or Path(k).name=='MUJOCO_LOG.TXT')==evidence]
        if paths:
            subprocess.run(['git','-C',str(repo),'--literal-pathspecs','add','--force','--pathspec-from-file=-','--pathspec-file-nul'],
                           input=b'\0'.join(os.fsencode(p) for p in paths)+b'\0',check=True)
            if read_git(repo,'diff','--cached','--name-only'):
                git(repo,'commit','--quiet','-m',msg)
    git(repo,'push','origin','main')
    head=read_git(repo,'rev-parse','HEAD')
    if read_git(repo,'ls-remote','origin','refs/heads/main').split()[0]!=head:
        raise RuntimeError('Remote main changed during verification')
    temp=receipt.with_suffix('.partial')
    temp.write_text(json.dumps({**old,**snapshot},sort_keys=True))
    temp.replace(receipt)
    print(f'{len(changed)} changed files. GitHub main verified at {head}.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkout',type=Path)
    sync(parser.parse_args().checkout)
