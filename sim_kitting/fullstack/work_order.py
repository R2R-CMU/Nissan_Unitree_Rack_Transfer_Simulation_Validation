"""Read the small set of written orders supported by the stocked simulator."""
import re
from .nissan_parts import NISSAN_PARTS

FAMILIES=('back_door_finisher','lh_upper_b_pillar','upper_hatch_finisher')
QUANTITIES={'one of each':3,'three of each':9,'five of each':15,'the full shipment':15,'all parts':15,'all fifteen parts':15}

def read_order(text):
    if not isinstance(text,str) or len(text)>160:
        raise ValueError('Enter a short rack order.')
    value=re.sub(r'\s+',' ',text.lower().strip().rstrip('.!')).strip()
    value=re.sub(r'^(?:move|transfer|send|pick) ','',value)
    count=QUANTITIES.get(value)
    match=re.fullmatch(r'(?:all )?(3|9|15) (?:parts|pieces)',value)
    if count or match:
        return {'mode':'batch','count':count or int(match[1])}
    match=re.fullmatch(r'(?:(.*?) from |from )?s(?:upplier(?: cell)? )?\s*0?(\d{1,2}) (?:to|into|→) d(?:estination(?: cell)? )?\s*0?(\d{1,2})',value)
    if not match:raise ValueError('Try “Move one of each” or “Move S8 to D8”.')
    source,target=int(match[2])-1,int(match[3])-1
    if not 0<=source<15 or not 0<=target<15:raise ValueError('Choose supplier and destination cells 1 through 15.')
    sku=FAMILIES[source%3]
    label=match[1]
    synonyms={'lh_upper_b_pillar':('b-pillar','b pillar','left upper b-pillar trim'),'upper_hatch_finisher':('hatch','upper hatch finisher'),'back_door_finisher':('back door','back-door finisher assembly')}
    if label and label.removeprefix('the ') not in synonyms[sku]:
        raise ValueError(f'S{source+1} contains {NISSAN_PARTS[sku]["label"].lower()}.')
    return {'mode':'single','count':1,'source':source,'target':target,'part':sku}
