"""Alternate top receiver: shorten the bow guides and leave a recess for the thumb."""
import xml.etree.ElementTree as ET
import numpy as np
from sim_kitting.fullstack.onboard_fixture import clear_hatch_flange
from sim_kitting.fullstack.compact_cell import cell,slot_name
from sim_kitting.physics.scene import nums

def hatch_top_receiver(xml, slot=2, cutout=True):
    xml=clear_hatch_flange(xml,{slot:'upper_hatch_finisher'})
    if not cutout:return xml
    root=ET.fromstring(xml);prefix=slot_name('target',slot);cart=root.find(".//body[@name='target_cart']");de=cart.find(f"geom[@name='{prefix}_shelf']")
    center=np.fromstring(de.get('pos'),sep=' ');sz=np.fromstring(de.get('size'),sep=' ');front,back=center[0]-sz[0],center[0]+sz[0]
    # Two bearing shoulders retain stock support on either side of the front thumb slot.
    depth=.071; half_notch=.036; slot_center=center[1];edge=front+depth
    attrs=de.attrib.copy()
    def set_box(g, name, x0,x1,y0,y1):
        g.set('name',name);g.set('pos',nums([.5*(x0+x1),.5*(y0+y1),center[2]]));g.set('size',nums([.5*(x1-x0),.5*(y1-y0),sz[2]]))
    set_box(de,prefix+'_shelf',edge,back,center[1]-sz[1],center[1]+sz[1])
    for sgn,(low,high) in enumerate(((center[1]-sz[1],slot_center-half_notch),(slot_center+half_notch,center[1]+sz[1]))):
        g=ET.SubElement(cart,'geom',attrs.copy());set_box(g,prefix+'_shelf_shoulder'+str(sgn),front,edge,low,high)
    return ET.tostring(root,encoding='unicode')
