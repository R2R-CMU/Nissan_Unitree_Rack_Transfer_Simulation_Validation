from pathlib import Path
from xml.etree import ElementTree as ET
from hashlib import sha256
import json,sys
a,b=(Path(f) for f in sys.argv[1:3]);c=0;faces=0
xs,ys=list(ET.parse(a).iter()),list(ET.parse(b).iter());assert len(xs)==len(ys)
for x,y in zip(xs,ys):
    assert x.tag==y.tag
    for k in set(x.attrib)|set(y.attrib):
        v,w=x.get(k),y.get(k)
        if v==w:continue
        if x.tag=='texture' and k=='file':
            assert sha256(Path(v).read_bytes()).digest()==sha256(Path(w).read_bytes()).digest(); faces+=1
        elif x.tag=='compiler' and k=='meshdir':
            assert Path(v).resolve()==Path(w).resolve(); c+=1
        else:raise Exception((x.tag,k,v,w))
print(json.dumps(dict(scene_nodes=len(xs),equal_physics_and_geometry=True,checked_texture_contents=faces,identical_mesh_source=c)))
