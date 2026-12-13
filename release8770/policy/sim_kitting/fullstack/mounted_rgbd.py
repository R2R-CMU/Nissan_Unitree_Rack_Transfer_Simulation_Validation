"""Legacy camera wrapper that takes extrinsics directly from the simulated world."""
import mujoco

from .head_camera import sensor_scene_options
from .onboard_part import MarkedPartFitter, rotation_error


class MountedRGBD(MarkedPartFitter):
    def __init__(self, model, width=640, height=360):
        self.model = model
        self.width, self.height = width, height
        self.renderer = mujoco.Renderer(model, height, width)
        self.options = sensor_scene_options()

    def close(self):
        self.renderer.close()

    def read(self, data, camera_name, around, family, prior_rotation):
        camera = self.model.camera(camera_name)
        self.renderer.update_scene(data, camera=camera_name, scene_option=self.options)
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        return self.fit(rgb, depth, data.cam_xpos[camera.id],
                        data.cam_xmat[camera.id].reshape(3, 3), camera.fovy[0],
                        around, family, prior_rotation)
