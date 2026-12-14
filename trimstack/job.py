"""Nominal rack metadata, explicit inventory capacity and protected asset verification."""
from pathlib import Path
import os, json, hashlib, tempfile
from datetime import datetime,timezone

ROOT=Path(os.environ.get("TRIM_ROOT",Path.home()/"nissan_workcell_2026-12-13")).resolve()
STORE=Path(os.environ.get("TRIM_RUNS",Path.home()/"nissan-dec-runs")).resolve()
def read(p):return json.loads(Path(p).read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def utc():return datetime.now(timezone.utc).isoformat(timespec='milliseconds')
def save(path,data):
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent,mode='w',delete=False) as f:
        json.dump(data,f,indent=2,allow_nan=False);f.write('\n')
        f.flush();os.fsync(f.fileno())
    os.replace(f.name,path)

def revision():
    import subprocess
    return os.environ.get('TRIM_REVISION') or subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()

def verify(root=ROOT):
    manifest=root/'SHA256SUMS'
    failing=[]
    for line in manifest.read_text().splitlines():
        check,name=line.split('  ',1)
        path=(root/name).resolve()
        if not path.is_relative_to(root) or not path.is_file() or sha(path)!=check:failing.append(name)
    if failing:raise ValueError('Workcell asset mismatch: '+', '.join(failing[:5]))
    return sha(manifest)

class Inventory:
    """Exactly one physical kit rack. An exchange requires a new explicit batch."""
    def __init__(self,root=ROOT):
        self.scene=read(root/'scene.json')
        self.byid={p['id']:p for p in self.scene['parts']}
        self.slots={s['id']:s for r in self.scene['racks'] for s in r['slots']}
        # Requested SKU comes from the nominal source-slot plan, never actual stocking.
        # A camera observation must still establish presence and pose.
        self.available={k:s['part'] for k,s in self.slots.items() if k.startswith('S')}
        self.filled={}
        if len(self.available)!=30 or len(self.slots)!=48:raise ValueError("Unexpected rack release")
    def next(self,src,requested=None):
        if src not in self.available:raise ValueError('Source is empty or unknown')
        part=self.available[src]
        dest=next((s for s,meta in self.slots.items() if s.startswith('D') and part in meta['compatible'] and s not in self.filled),None)
        if dest is None:raise ValueError('Kit rack needs exchange')
        if requested is not None and requested!=dest:raise ValueError('Next compatible opening is '+dest)
        return dict(source=src,destination=dest,part=part,experimental_single=part=='part1')
    def complete(self,order):
        assert order==self.next(order['source'])
        self.filled[order['destination']]=self.available.pop(order['source'])
    def validate_batch(self,sequence):
        import copy
        trial=copy.deepcopy(self);steps=[]
        for src in sequence:
            order=trial.next(src)
            trial.complete(order);steps.append(order)
        if not steps:raise ValueError("Choose a source")
        return steps

def check():
    print('Release checksum',verify())
    inv=Inventory()
    assert len(inv.validate_batch([f'S{i:02}' for i in [*range(1,13),*range(25,31)]]))==18
    for invalid in [['S01','S01'],['S00'],[f'S{i:02}' for i in range(1,14)],[]]:
        try:inv.validate_batch(invalid)
        except ValueError:continue
        raise AssertionError(invalid)
    assert inv.next('S13')['experimental_single']
    print('Order, shared capacity, no-repeat, empty and experimental checks passed')

if __name__=='__main__':check()
