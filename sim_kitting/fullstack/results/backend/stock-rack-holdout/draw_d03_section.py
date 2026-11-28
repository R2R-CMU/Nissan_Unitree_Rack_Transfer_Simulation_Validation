"""Plot the actual horizontal sections of the two stored D03 receiver meshes."""
from itertools import combinations, product
from pathlib import Path
import argparse

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.onboard_score import target_point


def section(folder, z=1.2):
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data=mujoco.MjData(model)
    goal,R=target_point(model,model.body('part_03').id,2,'upper_hatch_finisher')
    address=model.joint('part_03_free').qposadr.item()
    data.qpos[address:address+3]=goal
    mujoco.mju_mat2Quat(data.qpos[address+3:address+7],R.flatten())
    mujoco.mj_kinematics(model,data)
    polygons={}
    bits=np.array(list(product((-1,1),repeat=3)))
    for key in ['part_03_grasp_face','target_cell03_dunnage0','target_cell03_dunnage1']:
        geom=model.geom(key).id
        assert model.geom_type[geom]==mujoco.mjtGeom.mjGEOM_BOX
        corners=[local('target',data.geom_xpos[geom]+data.geom_xmat[geom].reshape(3,3)@(b*model.geom_size[geom])) for b in bits]
        meets=[]
        for i,j in combinations(range(8),2):
            if np.sum(bits[i]!=bits[j])!=1:continue
            a,b=corners[i],corners[j]
            if (a[2]-z)*(b[2]-z)<0:
                meets.append((a+(b-a)*(z-a[2])/(b[2]-a[2]))[:2]*1000)
        polygons[key]=cv2.convexHull(np.array(meets,dtype=np.float32)).reshape(-1,2)
    return polygons


def draw(original,revised,out):
    ww,hh=1360,668
    image=Image.new('RGB',(ww*2,hh*2),'#f5f6f1')
    ctx=ImageDraw.Draw(image)
    ink='#152923';muted='#4f655b';part='#80c9ea';part_edge='#215d77';guide='#4b5c52';over='#d8502b'
    def xy(x,y):return int(x*2),int(y*2)
    def font(size,bold=False):
        paths=['/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf','/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf']
        return ImageFont.truetype(next(p for p in paths if Path(p).is_file()),size*2)
    def label(x,y,value,size,color=ink,bold=False,anchor='lt'):
        ctx.text(xy(x,y),value,font=font(size,bold),fill=color,anchor=anchor)
    def line(points,fill,weight=1):
        ctx.line([xy(*a) for a in points],fill=fill,width=round(weight*2))
    def box(x,y,w,h,fill,outline=None,r=0):
        ctx.rounded_rectangle([xy(x,y),xy(x+w,y+h)],radius=r*2,fill=fill,outline=outline,width=2)
    def shape(p,fill,outline=None):
        pts=[xy(x,y) for x,y in p];ctx.polygon(pts,fill=fill)
        if outline:ctx.line(pts+[pts[0]],fill=outline,width=3,joint='curve')
    label(46,28,'How the D03 rack guide meets the hatch',39,bold=True)
    label(47,84,'Same part at its intended position in both simulated racks. Top view through the grasp feature, 1.20 m above the floor.',17,muted)
    for left,poly,title in [(46,original,'Original D03 guide'),(692,revised,'Shortened D03 guide')]:
        box(left,137,623,441,'#ffffff','#d4dcd4',14)
        label(left+25,161,title,24,bold=True)
        scale=2.54
        def point(a):return left+25+(a[0]-336)*scale,368-a[1]*scale
        grasp=poly['part_03_grasp_face'];near=poly['target_cell03_dunnage1']
        far=poly['target_cell03_dunnage0']
        shape([point(v) for v in grasp],part,part_edge)
        shape([point(v) for v in far],guide)
        shape([point(v) for v in near],guide)
        intersection_area,common=cv2.intersectConvexConvex(grasp,near)
        if intersection_area>0:
            shape([point(v) for v in common[:,0,:]],over)
        part_edge_x=float(grasp[:,0].max());guide_tip=float(near[:,0].min())
        x1=point([min(part_edge_x,guide_tip),0])[0];x2=point([max(part_edge_x,guide_tip),0])[0]
        marker_y=226; geometry_y=point(np.mean(near,axis=0))[1]
        hue=over if intersection_area else '#19654a'
        for px in (x1,x2):
            for py in range(marker_y+8,int(geometry_y),6):
                line([(px,py),(px,min(py+3,geometry_y))],hue,1)
            line([(px,marker_y-6),(px,marker_y+6)],hue,2)
        line([(x1,marker_y),(x2,marker_y)],hue,2)
        value=abs(part_edge_x-guide_tip)
        label((x1+x2)/2,marker_y-8,f'{value:.1f} mm '+('overlap' if intersection_area else 'gap'),20,hue,True,'mb')
        # A length scale is shared by the two panels.
        x1=left+32;y=558
        line([(x1,y),(x1+25*scale,y)],muted,2)
        for x in [x1,x1+25*scale]:line([(x,y-4),(x,y+4)],muted,2)
        label(x1+25*scale+10,y,'25 mm',13,muted,False,'lm')
        if not intersection_area:assert abs(value-30)<.1
        else:assert abs(value-30.7)<.1
    legend=[(46,part,'Hatch grasp feature'),(326,guide,'Rack guides'),(537,over,'Interference')]
    for x,color,title in legend:
        box(x,608,18,18,color,None,3);label(x+27,608,title,16)
    label(1314,617,'Aisle     →     Into rack',16,muted,False,'rm')
    image.resize((ww,hh),Image.Resampling.LANCZOS).save(out,optimize=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('original',type=Path);p.add_argument('modified',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    before=section(a.original);after=section(a.modified)
    assert np.allclose(before['part_03_grasp_face'],after['part_03_grasp_face'])
    draw(before,after,a.output)
