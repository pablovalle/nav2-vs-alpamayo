"""Sample MuJoCo state during a case and replay it after the simulator exits."""

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import NamedTemporaryFile, TemporaryDirectory
from time import monotonic
import xml.etree.ElementTree as ET

from .avatars import AVATARS, DEFAULT_AVATAR_ROOT
from .pedestrians import LIMBS

FPS = 20
WIDTH = 640
HEIGHT = 400


def read_trace_fps(directory: Path) -> int:
    metadata = directory / 'trace.json'
    return json.loads(metadata.read_text(encoding='utf-8'))['fps'] if metadata.is_file() else FPS


class TraceRecorder:
    def __init__(self, directory: Path, scene: Path, world, *, pedestrians=(), fps=FPS):
        if not 0 < fps <= 1 / world.dt:
            raise ValueError('Trace FPS must be positive and at most the simulation tick rate')
        directory.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(scene, directory / 'scene.xml')
        meshes = scene.parent / 'robot_assets'
        if meshes.is_dir():
            shutil.copytree(meshes, directory / meshes.name, dirs_exist_ok=True)
        (directory / 'trace.json').write_text(json.dumps({'fps': fps}), encoding='utf-8')
        avatars = {person.id: person.avatar for person in pedestrians if person.avatar is not None}
        appearances = directory / 'avatars.json'
        if avatars:
            appearances.write_text(json.dumps(avatars), encoding='utf-8')
        else:
            appearances.unlink(missing_ok=True)
        self.steps_per_frame = 1 / (world.dt * fps)
        self.frame = 0
        self.stream = (directory / 'state.jsonl').open('w', encoding='utf-8', buffering=1)
        self.capture(world)

    def capture(self, world):
        # Round each frame's time to a tick so fractional intervals do not drift.
        if world.steps >= round(self.frame * self.steps_per_frame):
            data = world.data
            sample = (data.qpos.tolist(), data.mocap_pos.tolist(), data.mocap_quat.tolist())
            self.stream.write(json.dumps(sample, separators=(',', ':')) + '\n')
            self.frame += 1

    def close(self):
        self.stream.close()


def _render_scene(directory, avatar_root, fps):
    mapping = directory / 'avatars.json'
    appearances = json.loads(mapping.read_text(encoding='utf-8')) if mapping.is_file() else {}
    return load_visual_scene(directory / 'scene.xml', appearances, avatar_root, fps=fps)


def load_visual_scene(scene, appearances, avatar_root, *, fps=FPS):
    """Compile a visual-only scene with the selected pedestrian skins."""
    import mujoco

    if not appearances:
        return mujoco.MjModel.from_xml_path(str(scene)), ()
    from .textured_avatar import Avatar, AvatarMotion

    tree = ET.parse(scene)
    root = tree.getroot()
    world = root.find('worldbody')
    assets = root.find('asset')
    if assets is None:
        assets = ET.SubElement(root, 'asset')
    skins = root.find('deformable')
    if skins is None:
        skins = ET.SubElement(root, 'deformable')
    bodies = {body.get('name'): body for body in world.findall('body')}
    loaded = {}
    bindings = []
    with TemporaryDirectory(prefix='rcpt-avatar-textures-') as textures:
        for person, avatar_id in appearances.items():
            if avatar_id not in loaded:
                spec = AVATARS[avatar_id]
                avatar = Avatar(spec.read(avatar_root), walk_clip=spec.walk_clip, idle_clip=spec.idle_clip)
                materials = avatar.add_materials(assets, f'avatar_{avatar_id}', Path(textures))
                loaded[avatar_id] = avatar, materials
            avatar, materials = loaded[avatar_id]
            # The replay uses the original mocap bodies and removes the primitive visual geometry.
            for part in ('body', *(limb[0] for limb in LIMBS)):
                body = bodies[f'pedestrian_{person}_{part}']
                for geom in body.findall('geom'):
                    body.remove(geom)
            body_name = f'pedestrian_{person}_body'
            bindings.append((avatar, body_name, avatar.attach(skins, body_name, materials)))
        # Compile next to the original XML so relative references still resolve.
        with NamedTemporaryFile(dir=scene.parent, suffix='.xml') as decorated:
            tree.write(decorated, encoding='utf-8', xml_declaration=True)
            decorated.flush()
            model = mujoco.MjModel.from_xml_path(decorated.name)
    return model, tuple(AvatarMotion(avatar, model, body, names, fps) for avatar, body, names in bindings)


class _RearCamera:
    """Walk along the robot's recent path at eye level."""

    HEIGHT_M = 1.56
    FOLLOW_DISTANCE_M = 2.25

    def __init__(self, model, camera, wall_group, *, fps=FPS):
        import numpy as np

        self.camera = camera
        self.fps = fps
        self.focus_blend = 1 - .84 ** (FPS / fps)
        self.speed_blend = 1 - .82 ** (FPS / fps)
        self.turn_blend = 1 - .74 ** (FPS / fps)
        self.body = int(model.jnt_bodyid[0])
        self.path = deque()
        self.focus = None
        self.traveled = 0.0
        self.speed = 0.0
        self.azimuth = None
        self.groups = np.zeros(6, dtype=np.uint8)
        self.groups[[1, wall_group]] = 1  # Visible architecture and objects.
        self.hit = np.empty(1, dtype=np.int32)
        model.vis.map.znear = 0.035 / model.stat.extent
        model.vis.global_.fovy = 58.0

    def _clearance(self, model, data, point, direction, distance):
        import mujoco
        import numpy as np

        origin = np.array([*point, self.HEIGHT_M])
        ray = np.array([*direction, 0.0])
        hit = mujoco.mj_ray(model, data, origin, ray, self.groups, True, self.body, self.hit)
        return distance if hit < 0 else max(0.0, min(distance, hit - 0.12))

    def _start_path(self, model, data, position):
        import numpy as np

        rotation = data.xmat[self.body]
        yaw = math.atan2(rotation[3], rotation[0])
        choices = []
        for offset in (0.0, -0.45, 0.45):
            angle = yaw + offset
            direction = np.array([-math.cos(angle), -math.sin(angle)])
            distance = self._clearance(model, data, position, direction, self.FOLLOW_DISTANCE_M)
            choices.append((distance - abs(offset), distance, direction))
        _, distance, direction = max(choices, key=lambda choice: choice[0])
        distance = max(0.14, distance)
        self.path.extend([(0.0, position + distance * direction), (distance, position.copy())])

    def _point_at(self, arc):
        previous_distance, previous_point = self.path[0]
        for distance, point in self.path:
            if distance > arc:
                fraction = (arc - previous_distance) / (distance - previous_distance)
                return previous_point + fraction * (point - previous_point)
            previous_distance, previous_point = distance, point
        return previous_point

    def _walk(self, model, data):
        distance = self.path[-1][0]
        preferred = max(self.traveled, distance - self.FOLLOW_DISTANCE_M)
        # Walk a little closer if following at the usual distance would lose sight at a corner.
        for advance in (0.0, 0.4, 0.8, 1.2):
            target = max(preferred, min(distance - 0.85, preferred + advance))
            delta = self._point_at(target) - self.focus
            separation = math.hypot(*delta)
            if separation < 0.2 or self._clearance(model, data, self.focus, delta / separation,
                                                  separation + 0.15) >= separation:
                break
        remaining = target - self.traveled
        wanted_speed = min(1.1, remaining / 0.7)
        self.speed += self.speed_blend * (wanted_speed - self.speed)
        self.traveled += min(remaining, self.speed / self.fps)
        while len(self.path) > 2 and self.path[1][0] <= self.traveled:
            self.path.popleft()
        return self._point_at(self.traveled)

    def update(self, model, data):
        position = data.xpos[self.body, :2]
        if self.focus is None:
            self.focus = position.copy()
            self._start_path(model, data, self.focus)
        else:
            self.focus += self.focus_blend * (position - self.focus)
            distance, point = self.path[-1]
            step = math.dist(self.focus, point)
            if step >= 0.045:
                self.path.append((distance + step, self.focus.copy()))

        eye = self._walk(model, data)
        dx, dy = self.focus - eye
        yaw = math.atan2(dy, dx)
        if self.azimuth is None:
            self.azimuth = yaw
        else:
            turn = math.remainder(yaw - self.azimuth, math.tau)
            limit = math.radians(48.0) / self.fps
            self.azimuth += max(-limit, min(limit, self.turn_blend * turn))
        distance = max(0.15, math.hypot(dx, dy))
        z = float(data.xpos[self.body, 2]) if model.body(self.body).name == 'base_link' else 0.94
        self.camera.lookat[:] = (eye[0] + distance * math.cos(self.azimuth),
                                 eye[1] + distance * math.sin(self.azimuth), z)
        self.camera.azimuth = math.degrees(self.azimuth)
        self.camera.elevation = math.degrees(math.atan2(z - self.HEIGHT_M, distance))
        self.camera.distance = math.hypot(distance, z - self.HEIGHT_M)


def render_video(directory: Path, output: Path, avatar_root: Path = Path(DEFAULT_AVATAR_ROOT), *,
                 camera_view='overhead', resolution=(WIDTH, HEIGHT), show_progress=False):
    import mujoco

    from .mainfloor_scene import CEILING_GEOM, OVERHEAD_GROUP
    from .scene import SCANNABLE_GROUP

    state_path = directory / 'state.jsonl'
    total = 0
    if show_progress:
        with state_path.open('rb') as stream:
            total = sum(1 for _ in stream)
        print(f'Renderizando vídeo ({os.environ.get("MUJOCO_GL", "default")}) · {total} fotogramas', flush=True)
    fps = read_trace_fps(directory)
    model, avatars = _render_scene(directory, avatar_root, fps)
    width, height = resolution
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance, camera.elevation, camera.azimuth = 5.5, -65.0, 135.0
    rear = _RearCamera(model, camera, SCANNABLE_GROUP, fps=fps) if camera_view == 'rear' else None
    options = mujoco.MjvOption()
    options.geomgroup[SCANNABLE_GROUP] = 1
    if rear is None and mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, CEILING_GEOM) >= 0:
        options.geomgroup[OVERHEAD_GROUP] = 0

    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix('.part.mp4')
    command = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
               '-s', f'{width}x{height}', '-r', str(fps), '-i', '-', '-an',
               '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '2', '-pix_fmt', 'yuv420p',
               '-movflags', '+faststart', str(temporary)]
    try:
        with state_path.open(encoding='utf-8') as trace, \
                mujoco.Renderer(model, height=height, width=width) as renderer, \
                subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            frames = 0
            last_update = monotonic()
            for line in trace:
                qpos, mocap_pos, mocap_quat = json.loads(line)
                data.qpos[:] = qpos
                data.mocap_pos[:] = mocap_pos
                data.mocap_quat[:] = mocap_quat
                for avatar in avatars:
                    avatar.apply(data, frames)
                mujoco.mj_forward(model, data)
                if rear is None:
                    camera.lookat[:] = (qpos[0], qpos[1], 0.6)
                else:
                    rear.update(model, data)
                renderer.update_scene(data, camera=camera, scene_option=options)
                encoder.stdin.write(renderer.render().tobytes())
                frames += 1
                now = monotonic()
                if show_progress and (frames == total or now - last_update >= 5):
                    print(f'Vídeo {frames}/{total} fotogramas ({frames / total:.0%})', flush=True)
                    last_update = now
            encoder.stdin.close()
            if encoder.wait() != 0 or not frames:
                raise RuntimeError('FFmpeg could not encode the recorded frames')
        temporary.replace(output)
    finally:
        temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('video', type=Path)
    parser.add_argument('--avatar-root', type=Path, default=Path(DEFAULT_AVATAR_ROOT))
    parser.add_argument('--progress', action='store_true', help='report video rendering progress')
    parser.add_argument('--camera', choices=('overhead', 'rear'), default='overhead')
    parser.add_argument('--resolution', type=int, nargs=2, default=(WIDTH, HEIGHT), metavar=('WIDTH', 'HEIGHT'))
    args = parser.parse_args()
    if any(value <= 0 or value % 2 for value in args.resolution):
        parser.error('--resolution needs positive even dimensions')
    render_video(args.trace, args.video, args.avatar_root, camera_view=args.camera,
                 resolution=args.resolution, show_progress=args.progress)


if __name__ == '__main__':
    main()
