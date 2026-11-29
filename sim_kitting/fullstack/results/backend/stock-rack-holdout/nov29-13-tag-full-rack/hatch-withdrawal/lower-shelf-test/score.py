from pathlib import Path
import sys,json
p=Path(__file__).resolve().parent
sys.path.insert(0,str(p.parent))
from clearance import measure
folder=Path(sys.argv[1])
r=measure(folder.name,sys.argv[2])
(p/(folder.name+'-clearance.json')).write_text(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')
