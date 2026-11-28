"""G1 rev 1.0 D435 mount from Unitree's URDF, with nominal RGB pinhole optics."""
import math
import xml.etree.ElementTree as ET

NAME = 'g1_head_rgb'
WIDTH, HEIGHT = 640, 360
VERTICAL_FOV_DEG = 42.
PITCH_RAD = .8307767239493009
POSITION = (.0576235, .01753, .42987)


def add_head_camera(root):
    if root.find(f".//camera[@name='{NAME}']") is not None:
        return
    torso = root.find(".//body[@name='torso_link']")
    if torso is None:
        raise ValueError('G1 torso frame missing for head RGB camera.')
    # ROS x-forward, y-left, z-up; MuJoCo camera looks down -z with +y up.
    ET.SubElement(torso, 'camera', name=NAME, mode='fixed',
                  pos=' '.join(map(str,POSITION)),
                  xyaxes=f'0 -1 0 {math.sin(PITCH_RAD)} 0 {math.cos(PITCH_RAD)}',
                  fovy=str(VERTICAL_FOV_DEG))


def sensor_scene_options():
    import mujoco
    options=mujoco.MjvOption()
    # Stock uses group 3 for metrology rays. MuJoCo's default display hides it.
    # Other visible diagnostic geometries, such as the contact pads, use group 4.
    options.geomgroup[3]=1
    return options


class HeadCamera:
    def __init__(self, model):
        import mujoco
        self.model = model
        self.options = sensor_scene_options()
        self.renderer = mujoco.Renderer(model, HEIGHT, WIDTH)

    def image(self, data):
        import mujoco
        mujoco.mj_camlight(self.model,data)
        self.renderer.update_scene(data, camera=NAME, scene_option=self.options)
        return self.renderer.render()

    def close(self):
        self.renderer.close()
