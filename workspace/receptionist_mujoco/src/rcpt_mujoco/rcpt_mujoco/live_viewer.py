"""Interactive MuJoCo view with the replay camera and pedestrian skins."""

import mujoco

from .scene import SCANNABLE_GROUP
from .video import FPS, _RearCamera, load_visual_scene


class VisualScene:
    def __init__(self, world, scene, pedestrians, avatar_root, *, fps=FPS):
        self.frame_steps = round(1 / (world.dt * fps))
        self.model, self.data = world.model, world.data
        self.avatars = ()
        appearances = {person.id: person.avatar for person in pedestrians if person.avatar}
        if appearances:
            self.model, self.avatars = load_visual_scene(scene, appearances, avatar_root, fps=fps)
            self.data = mujoco.MjData(self.model)
            self.sync(world)

    def sync(self, world):
        if not self.avatars:
            return
        # Keep skins and their visual geometry in the viewer's model only.
        self.data.time = world.data.time
        self.data.qpos[:] = world.data.qpos
        self.data.mocap_pos[:] = world.data.mocap_pos
        self.data.mocap_quat[:] = world.data.mocap_quat
        for avatar in self.avatars:
            avatar.apply(self.data, world.steps // self.frame_steps)
        mujoco.mj_forward(self.model, self.data)


class LiveViewer:
    def __init__(self, world, scene, pedestrians, avatar_root, camera_view):
        from mujoco.viewer import launch_passive

        self.visual = VisualScene(world, scene, pedestrians, avatar_root)
        self.model, self.data = self.visual.model, self.visual.data
        self.frame_steps = self.visual.frame_steps
        follow = camera_view == 'rear'
        self.handle = launch_passive(self.model, self.data, show_left_ui=not follow, show_right_ui=not follow)
        self.camera = None
        with self.handle.lock():
            self.handle.opt.geomgroup[SCANNABLE_GROUP] = 1
            if follow:
                self.camera = _RearCamera(self.model, self.handle.cam, SCANNABLE_GROUP)
                self.camera.update(self.model, self.data)
            else:
                self.handle.cam.lookat[:] = (*world.pose[:2], 0.6)
                self.handle.cam.distance = 7.0
        self.handle.sync()

    def sync(self, world):
        with self.handle.lock():
            self.visual.sync(world)
            if self.camera:
                self.camera.update(self.model, self.data)
        self.handle.sync()
