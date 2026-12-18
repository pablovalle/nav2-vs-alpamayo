"""Head-mounted RGB camera renderer for MuJoCo for visual navigation."""

from __future__ import annotations

import math
import os

import mujoco
import numpy as np

# G1 head-camera presets selectable via RCPT_G1_CAMERA_PRESET:
# - normal: original pilot camera (320x240, 1.18 m, -10 deg, default MuJoCo 45 deg fovy)
# - tilted_up: head tilted +10 deg up from normal (0 deg level horizon, 90 deg HFOV, 16:9)
# - alpamayo_g1_d455: exact NVIDIA Alpamayo 2 Edge Robotics Unitree G1 RealSense D455
#   (NVlabs/alpamayo2-edge-robotics: evaluation/VLN-CE/vlnce_eval/configs/cameras/g1_d455.yaml)
# - alpamayo_benchmark: exact NVIDIA Alpamayo 2 Edge Robotics base-model benchmark camera
#   (NVlabs/alpamayo2-edge-robotics: rendering/a2e_robotics_rendering/cameras/benchmark.yaml: 0.88 m, 0 deg, 120 deg HFOV, 1:1)
G1_CAMERA_PRESETS = {
    'normal': dict(width=320, height=240, hfov_deg=None, forward=0.14, lateral=0.0, height_m=1.18, pitch_deg=-10.0),
    'tilted_up': dict(width=640, height=360, hfov_deg=90.0, forward=0.14, lateral=0.0, height_m=1.18, pitch_deg=0.0),
    'alpamayo_g1_d455': dict(width=640, height=360, hfov_deg=90.0, forward=0.083, lateral=-0.027, height_m=1.32, pitch_deg=-24.5),
    'alpamayo_benchmark': dict(width=512, height=512, hfov_deg=120.0, forward=0.18, lateral=0.0, height_m=0.88, pitch_deg=0.0),
}


def add_g1_head_camera_mount_xml(pelvis, *, group: str = '1') -> None:
    """Attach a visual-only RealSense D455 + head bracket to G1's pelvis body in MuJoCo XML."""
    if os.environ.get('RCPT_G1_CAMERA_PRESET', 'normal').strip().lower() != 'alpamayo_g1_d455':
        return
    import xml.etree.ElementTree as ET

    if pelvis is None or pelvis.find('geom[@name="g1_d455_housing"]') is not None:
        return
    common = dict(contype='0', conaffinity='0', group=str(group), density='0')
    # Quaternions (w x y z) are immune to <compiler angle="degree|radian">
    q_arm = '0.992546 0 0.121869 0'    # +14 deg around +Y (tilts +X downward)
    q_cam = '0.977231 0 0.212178 0'    # +24.5 deg around +Y (tilts +X downward)
    # Lens cylinder axis (Z) rotated +90 deg -> +X, then +24.5 deg -> +114.5 deg around +Y
    q_lens = '0.540974 0 0.841039 0'   # cos(57.25 deg), 0, sin(57.25 deg), 0

    ET.SubElement(pelvis, 'geom', name='g1_cam_base_clamp', type='box',
                  pos='0.024 0 0.526', size='0.024 0.022 0.008', rgba='0.10 0.10 0.12 1', **common)
    ET.SubElement(pelvis, 'geom', name='g1_cam_support_arm', type='box',
                  pos='0.046 -0.013 0.534', quat=q_arm, size='0.024 0.011 0.007',
                  rgba='0.10 0.10 0.12 1', **common)
    # RealSense D455 anodized housing centered slightly behind optical origin (0.083, -0.027, 0.527)
    ET.SubElement(pelvis, 'geom', name='g1_d455_housing', type='box',
                  pos='0.064 -0.027 0.535', quat=q_cam, size='0.012 0.062 0.0145',
                  rgba='0.76 0.78 0.80 1', **common)
    # Front glossy black visor (+0.012 m along tilted +X -> dx=+0.0109, dz=-0.0050)
    ET.SubElement(pelvis, 'geom', name='g1_d455_visor', type='box',
                  pos='0.0749 -0.027 0.5300', quat=q_cam, size='0.002 0.058 0.011',
                  rgba='0.04 0.04 0.05 1', **common)
    for lname, ly in (('l', '0.015'), ('r', '-0.069'), ('rgb', '-0.015')):
        ET.SubElement(pelvis, 'geom', name=f'g1_d455_lens_{lname}', type='cylinder',
                      pos=f'0.0763 {ly} 0.5294', quat=q_lens, size='0.0055 0.0015',
                      rgba='0.06 0.14 0.28 1', **common)


class HeadRgbCamera:
    """Render first-person RGB frames from the robot’s calibrated camera pose."""

    def __init__(self, model: mujoco.MjModel, width: int | None = None, height: int | None = None, *, robot: str = 'g1'):
        self._model = model
        self._fovy_deg = None
        if robot == 'go2':
            self._mount = (0.30, 0.0, 0.38, 0.0)
            w, h = width or 320, height or 240
        else:
            preset_name = os.environ.get('RCPT_G1_CAMERA_PRESET', 'normal').strip().lower()
            if preset_name not in G1_CAMERA_PRESETS:
                raise ValueError(f'Unknown RCPT_G1_CAMERA_PRESET={preset_name!r}; expected one of {tuple(G1_CAMERA_PRESETS)}')
            cfg = G1_CAMERA_PRESETS[preset_name]
            self._mount = (cfg['forward'], cfg['lateral'], cfg['height_m'], cfg['pitch_deg'])
            w = width if width is not None else cfg['width']
            h = height if height is not None else cfg['height']
            if cfg['hfov_deg'] is not None:
                hfov_rad = math.radians(cfg['hfov_deg'])
                self._fovy_deg = math.degrees(2.0 * math.atan(math.tan(hfov_rad / 2.0) * (h / w)))
        self.width = int(w)
        self.height = int(h)
        if int(model.vis.global_.offwidth) < self.width:
            model.vis.global_.offwidth = self.width
        if int(model.vis.global_.offheight) < self.height:
            model.vis.global_.offheight = self.height
        self._renderer = mujoco.Renderer(model, height=self.height, width=self.width)
        # The hall and main floor place visible solids in the LiDAR group.
        # Use the same group as the video renderer without changing physics.
        self._rgb_options = mujoco.MjvOption()
        self._rgb_options.geomgroup[5] = 1  # SCANNABLE_GROUP in scene.py
        self._camera = mujoco.MjvCamera()
        self._camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self._camera.distance = 0.05

    def render(self, data: mujoco.MjData, pose: tuple[float, float, float]) -> np.ndarray:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        forward, lateral, height, pitch = self._mount
        elevation = math.radians(pitch)
        ex = x + forward * c - lateral * s
        ey = y + forward * s + lateral * c
        # A free camera looks towards the target from `distance` behind it.
        d = self._camera.distance
        self._camera.lookat[:] = (ex + d * math.cos(elevation) * c,
                                  ey + d * math.cos(elevation) * s,
                                  height + d * math.sin(elevation))
        self._camera.azimuth = math.degrees(yaw)
        self._camera.elevation = pitch
        prev_fovy = float(self._model.vis.global_.fovy)
        try:
            if self._fovy_deg is not None:
                self._model.vis.global_.fovy = self._fovy_deg
            self._renderer.update_scene(data, camera=self._camera, scene_option=self._rgb_options)
            return np.ascontiguousarray(self._renderer.render(), dtype=np.uint8)
        finally:
            if self._fovy_deg is not None:
                self._model.vis.global_.fovy = prev_fovy

    def close(self) -> None:
        self._renderer.close()
