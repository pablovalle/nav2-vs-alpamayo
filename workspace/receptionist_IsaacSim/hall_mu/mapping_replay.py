"""Play the recorded base and leg poses of Hall MU mapping pass 02."""
import math
from pathlib import Path
import time

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

from build_scene import camera
from camera import FollowCamera
from rcpt_isaacsim.go2 import config


def pose_matrix(position, orientation):
    return Gf.Matrix4d().SetRotate(orientation).SetTranslateOnly(position)


def joint_frame(position, orientation):
    return pose_matrix(Gf.Vec3d(position), Gf.Quatd(orientation))


def robot_pose_writer(stage, asset):
    root = UsdGeom.Xform.Define(stage, '/World/Go2Recorded')
    root.GetPrim().GetReferences().AddReference(str(asset))
    root_op = root.MakeMatrixXform()
    ops = {}
    for link in root.GetPrim().GetChildren():
        if link.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(link).CreateRigidBodyEnabledAttr(False)
            ops[link.GetPath()] = UsdGeom.Xformable(link).MakeMatrixXform()

    motor_indices = {name: index for index, name in enumerate(config()['joints'])}
    axes = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}
    base = root.GetPath().AppendChild('base')
    children = {}
    for link in root.GetPrim().GetChildren():
        for prim in link.GetChildren():
            joint = UsdPhysics.Joint(prim)
            if not joint or not joint.GetBody0Rel().GetTargets():
                continue
            joint.CreateJointEnabledAttr(False)
            parent, = joint.GetBody0Rel().GetTargets()
            child, = joint.GetBody1Rel().GetTargets()
            frame0 = joint_frame(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get())
            inverse1 = joint_frame(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get()).GetInverse()
            axis = axes.get(prim.GetAttribute('physics:axis').Get())
            index = motor_indices[prim.GetName()] if axis is not None else None
            children.setdefault(parent, []).append((child, frame0, inverse1, axis, index))

    def apply_links(parent, parent_matrix, angles):
        ops[parent].Set(parent_matrix)
        for child, frame0, inverse1, axis, index in children.get(parent, ()):
            spin = Gf.Matrix4d(1.)
            if axis is not None:
                spin.SetRotate(Gf.Rotation(axis, math.degrees(angles[index])))
            apply_links(child, inverse1 * spin * frame0 * parent_matrix, angles)

    def apply(position, orientation, angles):
        root_op.Set(pose_matrix(Gf.Vec3d(*map(float, position)), orientation))
        apply_links(base, Gf.Matrix4d(1.), angles)

    return base, apply


def replay(app, stage, robot_asset, headless):
    with np.load(Path(__file__).with_name('mapping_02.npz')) as track:
        times = track['time_s']
        positions = track['xyz_m']
        joints = track['joint_rad']
        quats = [Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))).GetNormalized()
                 for x, y, z, w in track['xyzw']]
    duration = times[-1]
    base, apply = robot_pose_writer(stage, robot_asset)
    mount = stage.GetDefaultPrim().GetCustomDataByKey('hall:cameraMount')
    front = camera(stage, str(base.AppendChild('FrontCamera')), mount,
                   (mount[0] + 1., mount[1], mount[2]),
                   stage.GetDefaultPrim().GetCustomDataByKey('hall:cameraFovy'))
    follow = camera(stage, '/World/Cameras/MappingFollow', (18., 11., 1.), (18., 10., .33), 49.)
    follow_op = follow.GetOrderedXformOps()[0]
    tracker = FollowCamera(distance=1.35, target_height=.37, eye_height=1.02)
    paths = (follow.GetPath(), front.GetPath(), '/World/Cameras/hall_overview')

    from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
    simulation = get_physx_simulation_interface()
    query = get_physx_scene_query_interface()
    simulation.simulate(1. / 500, 0.)
    simulation.fetch_results()

    def camera_clearance(origin, direction, radius):
        distance = radius

        def hit(candidate):
            nonlocal distance
            if candidate.collision.startswith(('/World/Collision/', '/World/Objects/')) and 'floor' not in candidate.collision:
                distance = min(distance, max(.25, candidate.distance - .10))
            return True

        query.raycast_all(origin.tolist(), direction.tolist(), radius + .10, hit)
        return distance

    overlap_hits = set()

    def check_robot_overlaps(position):
        def on_hit(hit):
            if hit.collision.startswith(('/World/Collision/', '/World/Objects/')) and 'floor' not in hit.collision:
                overlap_hits.add(hit.collision)
            return True

        query.overlap_sphere(.18, [float(position[0]), float(position[1]), .42], on_hit, False)

    def draw(elapsed, dt):
        right = int(np.clip(np.searchsorted(times, elapsed, side='right'), 1, len(times) - 1))
        left = right - 1
        weight = (elapsed - times[left]) / (times[right] - times[left])
        position = (1. - weight) * positions[left] + weight * positions[right]
        angles = (1. - weight) * joints[left] + weight * joints[right]
        orientation = Gf.Slerp(float(weight), quats[left], quats[right])
        apply(position, orientation, angles)
        direction = orientation.Transform(Gf.Vec3d(1., 0., 0.))
        yaw = np.arctan2(direction[1], direction[0])
        eye, focus = tracker.view((*position[:2], yaw), camera_clearance, dt)
        follow_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*focus),
                                             Gf.Vec3d(0., 0., 1.)).GetInverse())
        if headless:
            check_robot_overlaps(position)
        app.update()

    draw(0., 0.)
    if headless:
        for elapsed in np.r_[np.arange(.25, duration, .25), duration]:
            draw(elapsed, .25)
        if overlap_hits:
            raise RuntimeError(f'Mapping 02 overlapped environment colliders: {sorted(overlap_hits)}')
        print(f'Mapping 02 validado sin colisiones · {duration:.2f} s', flush=True)
        return

    import carb
    import omni.appwindow
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError('Isaac Sim did not provide a viewport')
    viewport.camera_path = paths[0]
    viewport.resolution = (1920, 1080)
    viewport.fill_frame = False
    for guide in ('grid', 'axis'):
        carb.settings.get_settings().set_bool(f'/persistent/app/viewport/{viewport.id}/guide/{guide}/visible', False)
    input_api = carb.input.acquire_input_interface()
    keyboard = omni.appwindow.get_default_app_window().get_keyboard()
    camera_index = 0

    def on_key(event):
        nonlocal camera_index
        if event.type == carb.input.KeyboardEventType.KEY_PRESS and event.input.name == 'C':
            camera_index = (camera_index + 1) % len(paths)
            viewport.camera_path = paths[camera_index]
        return True

    subscription = input_api.subscribe_to_keyboard_events(keyboard, on_key)
    print(f'Mapping 02 · {duration:.2f} s · C cambiar cámara', flush=True)
    start = time.monotonic()
    elapsed = 0.
    try:
        while app.is_running() and elapsed < duration:
            frame_start = time.monotonic()
            next_elapsed = min(frame_start - start, duration)
            draw(next_elapsed, next_elapsed - elapsed)
            elapsed = next_elapsed
            time.sleep(max(0., frame_start + 1. / 30 - time.monotonic()))
        if app.is_running():
            print('Mapping 02 terminado', flush=True)
        while app.is_running():
            app.update()
    finally:
        input_api.unsubscribe_to_keyboard_events(keyboard, subscription)
