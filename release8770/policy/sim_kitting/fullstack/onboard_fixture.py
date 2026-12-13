"""Install the independently tested removable hatch holder as a separate fixture option."""
import xml.etree.ElementTree as ET

from ..physics.scene import nums
from .compact_cell import cell,slot_name


def clear_hatch_flange(xml,pocket_families):
    """Keep both original moulded bow guides and cut back their rack-facing tips."""
    import numpy as np

    root=ET.fromstring(xml)
    cart=root.find(".//body[@name='target_cart']")
    for slot,family in pocket_families.items():
        if family!='upper_hatch_finisher':
            continue
        name=slot_name('target',slot)
        # The seated hatch flange projects 29.7 mm beyond the part origin.
        # Leave 30 mm of insertion clearance before the two bow guides begin.
        front=cell('target',slot)[0]+.036+.0297+.030
        for index in (0,1):
            geom=cart.find(f"geom[@name='{name}_dunnage{index}']")
            if geom is None or geom.get('type')!='box':
                raise ValueError(f'Missing narrow bow guide in {name}.')
            center=np.fromstring(geom.get('pos'),sep=' ')
            half=np.fromstring(geom.get('size'),sep=' ')
            back=center[0]+half[0]
            if front>=back:
                raise ValueError(f'The requested clearance would remove the bow guide in {name}.')
            center[0],half[0]=(back+front)/2,(back-front)/2
            geom.set('pos',nums(center))
            geom.set('size',nums(half))
    return ET.tostring(root,encoding='unicode')


def install_wide_hatch_cradles(xml, pocket_families):
    root=ET.fromstring(xml)
    cart=root.find(".//body[@name='target_cart']")
    if cart is None:
        raise ValueError('The receiving cart must exist before installing a cradle.')
    for slot,family in pocket_families.items():
        if family!='upper_hatch_finisher':
            continue
        prefix=slot_name('target',slot)+'_dunnage'
        for old in list(cart):
            if old.get('name','').startswith(prefix):
                cart.remove(old)
        _,y,z=cell('target',slot)
        # Dimensions of the project's wide nose cradle and front supports.
        pads=[('nose_base',[.491,y-.039,z+.033],[.042,.043,.008],0.)]
        for side in (-1,1):
            pads.append(('cheek'+str(side),[.491,y-.039+side*.035,z+.055],[.052,.004,.031],-side*.52))
        for side in (-1,1):
            pads.append(('foot'+str(side),[.392,y+side*.034,z+.004],[.038,.012,.004],0.))
        for suffix,position,extent,roll in pads:
            ET.SubElement(cart,'geom',name=prefix+'_'+suffix,type='box',pos=nums(position),size=nums(extent),
                          euler=nums([roll,0,0]),friction='.42 .007 .001',solref='.016 1',
                          contype='8',conaffinity='23',rgba='.29 .28 .27 1',group='0')
    return ET.tostring(root,encoding='unicode')
