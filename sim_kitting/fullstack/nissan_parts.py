"""Three shipping-list part families, modeled as compact rigid test articles.

The photograph identifies a light ribbed pillar panel, a long bowed dark strip,
and an open curved back-door moulding. No scanned geometry or mass is supplied.
The grasp boss and inspection markers are shared test-fixture assumptions.
"""
from ..physics.scene import PARTS

NISSAN_PARTS={
    'lh_upper_b_pillar':dict(label='Left upper B-pillar trim',profile='a_pillar_trim',
        half=(.017,.06,.046),mass=.094,color=(.84,.39,.12,1),shell=(.79,.78,.72,1)),
    'upper_hatch_finisher':dict(label='Upper hatch finisher',profile='air_duct',
        half=(.019,.054,.047),mass=.085,color=(.04,.57,.60,1),shell=(.18,.19,.195,1)),
    'back_door_finisher':dict(label='Back-door finisher assembly',profile='air_duct',
        half=(.019,.054,.047),mass=.099,color=(.30,.43,.82,1),shell=(.145,.15,.16,1))
}
def register_nissan_parts():
    for key,spec in NISSAN_PARTS.items():
        PARTS[key]={**spec,'nissan_shape':key,'grip_profile':spec['profile']}
    return tuple(NISSAN_PARTS)

def molded_shell(solid,key,hz,color):
    """Compound collision shapes, with the remaining 37% of each proxy's mass."""
    base=-hz
    if key=='lh_upper_b_pillar':
        # Two side walls surround a physical opening. The upper end flares.
        solid('left_edge',[.108,-.035,base+.008],[.064,.012,.008],.095,color,angle=-.06)
        solid('right_edge',[.109,.033,base+.008],[.064,.012,.008],.095,color,angle=.06)
        solid('front_web',[.067,0,base+.008],[.024,.032,.008],.08,color)
        solid('end_web',[.157,.002,base+.007],[.018,.052,.007],.07,color)
        for i,y in enumerate((-.031,.031)):
            solid('clip_'+str(i),[.15,y,base+.018],[.006,.006,.008],.015,(.71,.11,.10,1))
    elif key=='upper_hatch_finisher':
        # Recessed, shallow curve of the narrow upper strip with moulded ribs.
        for i,(x,y,angle) in enumerate(((.054,-.069,.23),(.067,-.028,.10),(.069,.016,-.035),(.064,.059,-.16),(.052,.098,-.28))):
            solid('bow_segment_'+str(i),[x,y,base+.008],[.019,.024,.007],.06,color,angle=angle)
        for i,y in enumerate((-.045,.012,.072)):
            solid('inside_rib_'+str(i),[.071,y,base+.017],[.018,.002,.005],.07/3,(.25,.26,.27,1))
    else:
        # An open U has two arms, a bridge and distinct mounting returns.
        for i,y in enumerate((-.055,.055)):
            solid('side_'+str(i),[.105,y,base+.009],[.055,.009,.009],.088,color)
            solid('return_'+str(i),[.056,y*.75,base+.012],[.017,.012,.010],.038,color,angle=(.52 if i==0 else -.52))
        solid('rounded_bridge',[.158,0,base+.009],[.012,.052,.009],.084,color)
        for i,y in enumerate((-.045,.045)):
            solid('bridge_corner_'+str(i),[.15,y,base+.009],[.014,.016,.009],.017,color,angle=(.6 if i==0 else -.6))
