"""Predeclare small development experiments before any run. No production KPI assumptions."""
import argparse,subprocess,sys,re,time,json
from concurrent.futures import ThreadPoolExecutor
from .job import STORE,ROOT,save,sha,utc
from pathlib import Path

def matrix(suite):
    if suite=='sling':
        return [(f'S{i:02}',0,'standard',True,'native',True) for i in range(13,25)]
    if suite=='stock':
        return [(f'S{i:02}',0,'standard',True,'native',True) for i in range(1,31)]
    if suite=='shift':
        return [(f'S{i:02}',s,'standard',True,'native',True) for s in [811,932] for i in [1,7,13,19,25,28]]
    if suite=='paired':
        return [(f'S{i:02}',0,'standard',False,b,True) for i in (13,7,28) for b in ('native','warp')]
    if suite=='ablations':
        return [(f'S{i:02}',0,p,False,'native',d) for i in [13,7,28] for p,d in [('standard',False),('fine',True)]]
    raise ValueError(suite)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('name');p.add_argument('suite',choices=['stock','paired','shift','ablations','sling'])
    p.add_argument('--jobs',type=int,default=1)
    args=p.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]{1,30}',args.name):p.error('bad name')
    if args.suite=='paired' and args.jobs!=1:p.error('paired backend tests must run sequentially')
    tasks={}
    for slot,seed,profile,stock,backend,depth in matrix(args.suite):
        run=f'{args.name}-{slot}-{seed}-{backend}-{profile}'
        cmd=['-m','trimstack.engine','--id',run,'--left-rest', 'off', '--slot',slot,'--backend',backend,
             '--seed',str(seed),'--profile',profile]+(['--stock'] if stock else [])+([] if depth else ['--rgb'])
        tasks[run]=cmd
    path=STORE/'studies'/args.name
    path.mkdir(parents=True,exist_ok=False)
    save(path/'plan.json',dict(start=utc(),suite=args.suite,engineering=True,
         banks={p.name:sha(p) for p in (STORE/'libraries').glob('part*.json')},
         code={p.name:sha(p) for p in Path(__file__).parent.glob('*.py')},tasks=tasks))
    def one(item):
        name,cmd=item
        with (path/(name+'.log')).open('x') as f:
            rc=subprocess.call([sys.executable,*cmd],stdout=f,stderr=f)
        print(name,rc,flush=True)
        return name,rc
    with ThreadPoolExecutor(args.jobs) as pool:status=dict(pool.map(one,tasks.items()))
    save(path/'status.json',{'end':utc(),'subprocess_exit':status})
    if any(status.values()):raise SystemExit(1)
if __name__=='__main__':main()
