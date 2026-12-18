"""Isaac Sim worker. Only this process advances the floating-base physics."""
import base64
from contextlib import ExitStack, suppress
import json
import math
import os
from pathlib import Path
import shutil
import socket
import sys
import traceback

import numpy as np


def reply(channel, value):
    channel.sendall(json.dumps(value, allow_nan=False).encode() + b'\n')


def simulate(app, channel, reader, cfg, cleanup):
    import carb
    import omni.usd

    settings = carb.settings.get_settings()
    settings.set_bool('/rtx-transient/dlssg/enabled', False)
    settings.set_bool('/rtx/post/motionblur/enabled', False)
    settings.set_bool('/rtx/post/histogram/enabled', False)
    settings.set_bool('/rtx/pathtracing/optixDenoiser/temporalMode/enabled', False)
    if cfg['renderer'] == 'RaytracedLighting':
        if cfg['light']:
            settings.set_int('/rtx/post/dlss/execMode', 2)
        else:
            settings.set_int('/rtx/reflections/maxReflectionBounces', 2)
        settings.set_int('/rtx/directLighting/sampledLighting/samplesPerPixel', 2 if cfg['light'] else 4)
    from isaacsim.core.api import World
    from omni.kit.viewport.utility import capture_viewport_to_file, create_viewport_window, get_active_viewport
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

    from recording import ViewportRecording
    from sensors import Sensors
    from actors import Actors
    from camera import FollowCamera
    from usd_scene import ROBOT, PELVIS

    out = Path(cfg['out'])
    source = Path(cfg['scene'])
    hall = cfg.get('hall', False)
    stage_file = source
    if not hall:
        stage_file = out / 'reception.usdc'
        shutil.copyfile(source, stage_file)
        shutil.copytree(source.parent / 'textures', out / 'textures', dirs_exist_ok=True)
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(stage_file)):
        raise RuntimeError(f'Cannot open {stage_file}')
    if hall:
        for _ in range(3):
            app.update()
    stage = ctx.get_stage()
    if hall:
        stage.SetEditTarget(stage.GetSessionLayer())
    else:
        # Disable invisible SLAM-noise residual boxes (survey_detail_*) so vision
        # policies, LiDAR, and PhysX all share the exact same visible 3D environment.
        for prim in list(stage.Traverse()):
            if prim.GetName().startswith('survey_detail_'):
                prim.SetActive(False)
    start_x, start_y, start_yaw = cfg['start']
    go2 = cfg.get('robot') == 'go2'
    robot_path, base_path = ROBOT, PELVIS
    if go2:
        from rcpt_isaacsim.go2 import prepare_clean_usd

        if not hall:
            stage.GetPrimAtPath(ROBOT).SetActive(False)
        robot_path, base_path = '/World/Go2', '/World/Go2/base'
        robot_xform = UsdGeom.Xform.Define(stage, robot_path)
        robot_xform.GetPrim().GetReferences().AddReference(prepare_clean_usd(cfg['robot_usd']))
    elif hall:
        from hall_mu.g1_asset import add_g1

        robot_xform = add_g1(stage)
    else:
        robot_xform = UsdGeom.Xform(stage.GetPrimAtPath(ROBOT))
    if go2 or hall:
        robot_xform.ClearXformOpOrder()
        translate = robot_xform.AddTranslateOp()
        rotate = robot_xform.AddRotateZOp()
    else:
        translate, rotate = robot_xform.GetOrderedXformOps()
    # Clear the floor during World.reset() before setting the policy pose.
    translate.Set(Gf.Vec3d(start_x, start_y, .65 if go2 else .2 if hall else 0.))
    rotate.Set(float(np.degrees(start_yaw)))
    actors = Actors(stage, cfg['people'], cfg['objects'], Path(cfg['avatar_root']), out / 'textures', hall=hall)
    floor_mat = UsdShade.Material.Define(stage, '/World/Materials/Contact')
    friction = UsdPhysics.MaterialAPI.Apply(floor_mat.GetPrim())
    friction.CreateStaticFrictionAttr(1.)
    friction.CreateDynamicFrictionAttr(.9)
    friction.CreateRestitutionAttr(0.)
    if go2 or hall:
        # Make collider and Go2 visual overrides local so Hydra never stalls on instanced articulated visuals.
        for link in stage.GetPrimAtPath(robot_path).GetChildren():
            for child_name in ('collisions', 'visuals') if go2 else ('collisions',):
                child = link.GetChild(child_name)
                if child and child.IsInstance():
                    child.SetInstanceable(False)
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            contact = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            contact.CreateContactOffsetAttr(.004)
            contact.CreateRestOffsetAttr(0.)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(floor_mat, materialPurpose='physics')
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) and str(prim.GetPath()).startswith(robot_path + '/'):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
            if go2:
                rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                rigid.CreateMaxDepenetrationVelocityAttr(1.)
                rigid.CreateLinearDampingAttr(0.)
                rigid.CreateAngularDampingAttr(0.)
        if prim.IsA(UsdPhysics.RevoluteJoint) and str(prim.GetPath()).startswith(robot_path + '/'):
            phys = PhysxSchema.PhysxJointAPI.Apply(prim)
            phys.CreateArmatureAttr(0. if go2 else .01)
            phys.CreateJointFrictionAttr(0.)
            if go2:
                phys.CreateMaxJointVelocityAttr(float(np.degrees(cfg['motor_speed_limit'])))
            if go2 or hall:
                state = PhysxSchema.JointStateAPI.Apply(prim, 'angular')
                state.CreatePositionAttr(float(np.degrees(cfg['home'][cfg['joints'].index(prim.GetName())])))
                state.CreateVelocityAttr(0.)
    robot_api = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(base_path))
    robot_api.CreateEnabledSelfCollisionsAttr(False)
    robot_api.CreateSolverPositionIterationCountAttr(12)
    robot_api.CreateSolverVelocityIterationCountAttr(4)
    camera = UsdGeom.Camera.Define(stage, '/World/Cameras/Follow')
    camera.CreateHorizontalApertureAttr(20.955)
    camera.CreateFocalLengthAttr(15.)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.035, 160.))
    camera_pose = camera.AddTransformOp()

    rgb_camera_enabled = bool(cfg.get('rgb_camera', False))
    head_camera_pose = None
    rgb_annotator = None
    g1_camera_presets = {
        'normal': dict(size=(320, 240), hfov_deg=87.2, forward=0.14, lateral=0.0, height=1.18, pitch_deg=-10.0),
        'tilted_up': dict(size=(640, 360), hfov_deg=90.0, forward=0.14, lateral=0.0, height=1.18, pitch_deg=0.0),
        'alpamayo_g1_d455': dict(size=(640, 360), hfov_deg=90.0, forward=0.083, lateral=-0.027, height=1.32, pitch_deg=-24.5),
        'alpamayo_benchmark': dict(size=(512, 512), hfov_deg=120.0, forward=0.18, lateral=0.0, height=0.88, pitch_deg=0.0),
    }
    preset_name = os.environ.get('RCPT_G1_CAMERA_PRESET', 'normal').strip().lower()
    if preset_name not in g1_camera_presets:
        raise ValueError(f'Unknown RCPT_G1_CAMERA_PRESET={preset_name!r}; expected one of {tuple(g1_camera_presets)}')
    g1_cam = g1_camera_presets[preset_name]
    head_cam_size = (320, 240) if go2 else g1_cam['size']
    if rgb_camera_enabled:
        head_cam = UsdGeom.Camera.Define(stage, '/World/Cameras/HeadRGB')
        aperture = 20.955
        hfov_deg = 87.2 if go2 else g1_cam['hfov_deg']
        head_cam.CreateHorizontalApertureAttr(aperture)
        head_cam.CreateVerticalApertureAttr(aperture * head_cam_size[1] / head_cam_size[0])
        head_cam.CreateFocalLengthAttr(aperture / (2.0 * math.tan(math.radians(hfov_deg) / 2.0)))
        head_cam.CreateClippingRangeAttr(Gf.Vec2f(.05, 80.))
        head_camera_pose = head_cam.AddTransformOp()

    # Attach a visual-only RealSense D455 + head bracket on G1 when using the
    # official Alpamayo G1 head-mount preset (zero collision, zero mass).
    if not go2 and preset_name == 'alpamayo_g1_d455':
        from usd_scene import material

        mount_root = UsdGeom.Xform.Define(stage, base_path + '/HeadCameraMount')
        bracket_mat = material(stage, 'G1HeadMountBracket', (0.10, 0.10, 0.12, 1.0), roughness=0.55)
        body_mat = material(stage, 'G1RealSenseD455Body', (0.76, 0.78, 0.80, 1.0), roughness=0.32)
        visor_mat = material(stage, 'G1RealSenseD455Visor', (0.04, 0.04, 0.05, 1.0), roughness=0.12)
        lens_mat = material(stage, 'G1RealSenseD455Lens', (0.06, 0.14, 0.28, 1.0), roughness=0.08)

        def _add_mount_box(name, pos, size, pitch_deg, mat, parent_path=str(mount_root.GetPath())):
            box = UsdGeom.Cube.Define(stage, f'{parent_path}/{name}')
            box.CreateSizeAttr(1.0)
            box.AddTranslateOp().Set(Gf.Vec3d(*pos))
            if pitch_deg:
                box.AddRotateYOp().Set(float(-pitch_deg))
            box.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(mat)

        # Head crown clamp pad & angled support arm sitting flush on G1's head
        _add_mount_box('BaseClamp', (0.024, 0.0, 0.526), (0.048, 0.044, 0.016), 0.0, bracket_mat)
        _add_mount_box('SupportArm', (0.046, -0.013, 0.534), (0.048, 0.022, 0.014), -14.0, bracket_mat)

        # RealSense D455 housing tilted -24.5 deg, positioned slightly behind optical center (0.083, -0.027, 0.527)
        cam_xform = UsdGeom.Xform.Define(stage, str(mount_root.GetPath()) + '/RealSenseD455')
        cam_xform.AddTranslateOp().Set(Gf.Vec3d(0.064, -0.027, 0.535))
        cam_xform.AddRotateYOp().Set(24.5)
        cam_path = str(cam_xform.GetPath())
        _add_mount_box('Housing', (0.0, 0.0, 0.0), (0.024, 0.124, 0.029), 0.0, body_mat, cam_path)
        _add_mount_box('FrontVisor', (0.012, 0.0, 0.0), (0.004, 0.116, 0.022), 0.0, visor_mat, cam_path)
        for lname, ly in (('LensLeft', 0.042), ('LensRight', -0.042), ('LensRGB', 0.012)):
            lens = UsdGeom.Cylinder.Define(stage, f'{cam_path}/{lname}')
            lens.CreateAxisAttr('X')
            lens.CreateRadiusAttr(0.0055)
            lens.CreateHeightAttr(0.003)
            lens.AddTranslateOp().Set(Gf.Vec3d(0.0135, ly, 0.0))
            UsdShade.MaterialBindingAPI.Apply(lens.GetPrim()).Bind(lens_mat)

    def follow(eye, target):
        camera_pose.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())

    def update_head_camera(px, py, pyaw):
        if head_camera_pose is None:
            return
        c, s = float(np.cos(pyaw)), float(np.sin(pyaw))
        if go2:
            fwd, lat, height, pitch_deg = 0.30, 0.0, 0.38, 0.0
        else:
            fwd, lat, height, pitch_deg = g1_cam['forward'], g1_cam['lateral'], g1_cam['height'], g1_cam['pitch_deg']
        ex = px + fwd * c - lat * s
        ey = py + fwd * s + lat * c
        dz = 2.0 * math.tan(math.radians(pitch_deg))
        eye = Gf.Vec3d(ex, ey, height)
        target = Gf.Vec3d(ex + 2.0 * c, ey + 2.0 * s, height + dz)
        head_camera_pose.Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())

    game_controls = cfg.get('game_controls', False)
    tracking = (FollowCamera(distance=1.7, target_height=.37, eye_height=1.05, match_heading=game_controls)
                if go2 else FollowCamera(distance=2.25, match_heading=game_controls))
    viewport = get_active_viewport()
    if viewport is None and cfg.get('video_file'):
        width, height = cfg['resolution']
        window = create_viewport_window('Navigation recording', width=width, height=height)
        viewport = window.viewport_api if window is not None else None
    if viewport is not None:
        for guide in ('grid', 'axis'):
            settings.set_bool(f'/persistent/app/viewport/{viewport.id}/guide/{guide}/visible', False)
        viewport.camera_path = str(camera.GetPath())
        viewport.fill_frame = False
        viewport.resolution = tuple(cfg['resolution'])
    if cfg.get('ffmpeg') and viewport is None:
        message = 'No Isaac Sim viewport is available to record'
        if not cfg.get('video_file'):
            raise RuntimeError(message)
        print(f'Video recording error: {message}', flush=True)
    world = World(stage_units_in_meters=1., physics_dt=cfg['dt'], rendering_dt=1/25 if hall else 1/30,
                  physics_prim_path='/World/Physics')
    sensors = Sensors(stage, actors, robot_path=robot_path, study=cfg.get('study', False), hall=hall)
    world.reset()
    cleanup.callback(world.stop)
    follow(*tracking.view(cfg['start'], sensors.camera_clearance, dt=0.))
    update_head_camera(*cfg['start'])
    if rgb_camera_enabled:
        import omni.replicator.core as rep

        rgb_rp = rep.create.render_product('/World/Cameras/HeadRGB', head_cam_size)
        rgb_annotator = rep.AnnotatorRegistry.get_annotator('rgb')
        rgb_annotator.attach([rgb_rp])
    if not hall:
        stage.GetRootLayer().Save()
    robot = world.physics_sim_view.create_articulation_view(base_path)
    if robot.count != 1:
        raise RuntimeError(f'PhysX did not find an articulation at {base_path}')
    clearance = None
    if cfg.get('clearance_ids'):
        try:
            from collider_distances import ColliderDistances

            clearance = ColliderDistances(stage, robot, sensors.scannable, set(cfg['clearance_ids']), robot_path=robot_path)
        except (ImportError, ValueError, RuntimeError) as exc:
            print(f'Surface-distance data unavailable: {exc}', flush=True)
    names = list(robot.shared_metatype.dof_names)
    if set(names) != set(cfg['joints']):
        raise ValueError(f'Unexpected PhysX joint order or names: {names}')
    order = np.array([names.index(name) for name in cfg['joints']])
    dc_order = np.argsort(order)
    kp, kd, limits = (np.array(cfg[k])[dc_order] for k in ('kp', 'kd', 'limits'))
    indices = np.array([0], dtype=np.int32)
    home = np.array(cfg['home'], dtype=np.float32)[dc_order][None, :]
    robot.set_dof_positions(home, indices)
    robot.set_dof_velocities(np.zeros_like(home), indices)
    if go2 or hall:
        root_pose = np.array([[start_x, start_y, cfg['initial_height'], 0., 0.,
                               np.sin(start_yaw / 2), np.cos(start_yaw / 2)]], dtype=np.float32)
        robot.set_root_transforms(root_pose, indices)
        robot.set_root_velocities(np.zeros((1, 6), dtype=np.float32), indices)
    recording = None
    if cfg.get('ffmpeg') and viewport is not None:
        crf = 12 if cfg['renderer'] == 'PathTracing' else 16
        video_path = Path(cfg['video_file']) if cfg.get('video_file') else out / 'isaacsim.mp4'
        recording = ViewportRecording(video_path, cfg['ffmpeg'], cfg['video_fps'], crf)
        cleanup.callback(recording.close, app)
    frame_index = 0
    keyboard_velocity = (0., 0., 0.)
    if game_controls:
        from game_controls import KeyboardDrive
        drive = KeyboardDrive(cfg['robot'])
        cleanup.callback(drive.close)
    reply(channel, {'ready': True})
    elapsed = 0.
    last_frame = 0.
    native_physics_steps = 0
    if hall:
        from omni.physx import get_physx_simulation_interface

        simulation = get_physx_simulation_interface()
        physics_step = 0
    for line in reader:
        msg = json.loads(line)
        if msg is None:
            break
        if not app.is_running():
            if game_controls:
                reply(channel, {'closed': True})
            break
        if 'rays' in msg:
            reply(channel, sensors.raycast(msg))
            continue
        sensors.touched = set(sensors.active.values())
        sensors.study_touched = set(sensors.study_active.values())
        actors.move(msg['actors'])
        target = np.array(msg['target'])[dc_order]
        if go2:
            kp, kd = (np.array(msg[key])[dc_order] for key in ('kp', 'kd'))
        clearance_steps = []
        for step in range(cfg['substeps']):
            speed = robot.get_dof_velocities()
            effort = kp*(target - robot.get_dof_positions()) - kd*speed
            if not go2:
                effort -= .001*speed + .1*np.sign(speed)
            robot.set_dof_actuation_forces(np.clip(effort, -limits, limits).astype(np.float32), indices)
            if hall:
                # The baked Hall stage can make Isaac Sim fall back to 60 Hz.
                simulation.simulate(cfg['dt'], physics_step * cfg['dt'])
                simulation.fetch_results()
                physics_step += 1
            else:
                world.step(render=False)
            native_physics_steps += 1
            if clearance is not None:
                stamp = elapsed + (step + 1) * cfg['dt']
                clearance_steps.append((stamp, clearance.measure()))
        elapsed += cfg['dt']*cfg['substeps']
        x, y, z, qx, qy, qz, qw = robot.get_root_transforms()[0].tolist()
        rgb_payload = None
        if msg['render'] or msg.get('capture_rgb'):
            yaw = np.arctan2(2*(qw*qz + qx*qy), 1-2*(qy*qy + qz*qz))
            frame_dt = elapsed - last_frame
            if msg['render']:
                follow(*tracking.view((x, y, yaw), sensors.camera_clearance, dt=frame_dt))
                actors.animate(msg['actors'], elapsed, frame_dt)
                last_frame = elapsed
                if recording:
                    index = round((elapsed - cfg['dt']*cfg['substeps']) * cfg['video_fps']) if game_controls else frame_index
                    recording.schedule(viewport, index)
                    frame_index += 1
            if msg.get('capture_rgb'):
                update_head_camera(x, y, yaw)
            world.render()
            if msg.get('capture_rgb') and rgb_annotator is not None:
                rgba = rgb_annotator.get_data()
                if rgba is not None and getattr(rgba, 'ndim', 0) == 3 and rgba.shape[2] >= 3:
                    rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                    rgb_payload = {
                        'w': int(rgb.shape[1]),
                        'h': int(rgb.shape[0]),
                        'data': base64.b64encode(rgb.tobytes()).decode('ascii'),
                    }
            if game_controls and msg['render']:
                if not app.is_running():
                    reply(channel, {'closed': True})
                    break
                keyboard_velocity = drive.command()
            if cfg.get('capture') and elapsed >= 1. and viewport:
                capture_viewport_to_file(viewport, str(out / 'vista-rtx.png'))
                cfg['capture'] = False
        velocity = robot.get_root_velocities()[0].tolist()
        orientation = Gf.Quatd(qw, Gf.Vec3d(qx, qy, qz))
        omega = orientation.GetInverse().Transform(Gf.Vec3d(*velocity[3:]))
        state = {
            'native_physics_steps': native_physics_steps,
            'native_physics_dt_s': cfg['dt'],
            'contacts': sorted(sensors.touched),
            'study_contacts': sorted(sensors.study_touched),
            'study_clearance_steps': clearance_steps,
            'qpos': [x, y, z, qw, qx, qy, qz, *robot.get_dof_positions()[0, order].tolist()],
            'qvel': [*velocity[:3], *omega, *robot.get_dof_velocities()[0, order].tolist()],
        }
        if game_controls:
            state['keyboard_velocity'] = keyboard_velocity
        if rgb_payload is not None:
            state['rgb'] = rgb_payload
        reply(channel, state)


def main():
    peer = socket.socket(fileno=int(sys.argv[1]))
    with peer, peer.makefile('rb') as reader:
        cfg = json.loads(reader.readline())
        from isaacsim import SimulationApp
        width, height = cfg['resolution']
        options = {
            'headless': cfg['headless'],
            'renderer': cfg['renderer'],
            'width': width,
            'height': height,
            'anti_aliasing': 3 if cfg['light'] else 4,
            'window_width': 1440,
            'window_height': 900,
            'multi_gpu': False,
            'fast_shutdown': False,
            'disable_viewport_updates': cfg['headless'] and not (cfg['capture'] or cfg.get('ffmpeg') or cfg.get('rgb_camera')),
        }
        if os.environ.get('RCPT_ISAAC_THREADS'):
            options['limit_cpu_threads']=int(os.environ['RCPT_ISAAC_THREADS'])
        if cfg['renderer'] == 'PathTracing':
            options.update(samples_per_pixel_per_frame=32, max_bounces=8,
                           max_specular_transmission_bounces=12, denoiser=True)
        app = SimulationApp(options)
        try:
            with ExitStack() as cleanup:
                simulate(app, peer, reader, cfg, cleanup)
        except Exception as exc:
            traceback.print_exc()
            with suppress(OSError):
                reply(peer, {'error': str(exc)})
            raise
        finally:
            app.close()


if __name__ == '__main__':
    main()
