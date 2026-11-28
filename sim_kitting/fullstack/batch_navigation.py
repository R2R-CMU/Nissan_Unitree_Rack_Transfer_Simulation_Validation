"""Surveyed multi-bank map, physical marker faces and the bank selected by the order."""
from pathlib import Path
import cv2
import numpy as np
from . import navigation as n
from ..physics.scene import INDUSTRIAL_PITCH as PITCH


def surveyed(source_centers,target_centers):
    result={30:np.array([.76,1.01,1.26])}
    for target, centers in enumerate((source_centers,target_centers)):
        for bank, y in enumerate(centers):
            first=100+target*90+bank*6
            for col in range(3):
                result[first+col]=np.array([.229 if target else .254,y+(col-1)*PITCH+.145,1.257])
            for side in range(2):
                result[first+3+side]=np.array([.58,y+(side-.5)*.47,1.42])
    return result


def add_batch_navigation_fixtures(root,source_centers,target_centers):
    # A single bank scene may already have camera/sensors registered. Remove just
    # the old marker set and those sensors before fitting this survey.
    for parent in root.iter():
        for c in list(parent):
            name=c.get('name','')
            if name.startswith('dock_tag_') or name in ('dock_rgb','nav_attitude','nav_left_foot','nav_right_foot'):
                parent.remove(c)
    n.add_navigation_fixtures(root,surveyed(source_centers,target_centers))


class BatchNavigator(n.DockNavigator):
    def __init__(self,model,data,source_centers,target_centers,initial_pose=None):
        super().__init__(model,data,initial_pose=initial_pose)
        self.source_centers=tuple(source_centers)
        self.target_centers=tuple(target_centers)
        centers=(*self.source_centers,*self.target_centers)
        self.surveyed_tags=surveyed(self.source_centers,self.target_centers)
        self.map.origin=np.array([-.85,min(centers)-1.0])
        self.map.shape=(31,int(np.ceil((max(centers)+1.0-self.map.origin[1])/self.map.resolution))+1)
        self.map.boxes=[(.27,y-.48,.61,y+.48) for y in centers]
        self.select_banks(0,0)
    def select_banks(self,src_bank,dst_bank):
        self.station_centers={'source':self.source_centers[src_bank],'target':self.target_centers[dst_bank],'destination':self.target_centers[dst_bank]}
        self.target_key=None
        self.route=[]


if __name__=='__main__':
    # Committed texture assets let a read-only install construct the enlarged scene.
    for tag in surveyed([-4.32,-3.24,-2.16,-1.08,0],[2.02,3.10,4.18,5.26,6.34]):
        file=n.TAG_DIR/f'dock_tag_{tag}.png'
        if not file.exists():
            image=cv2.aruco.generateImageMarker(n.TAG_FAMILY,tag,192)
            cv2.imwrite(str(file),np.pad(image,24,constant_values=255))
