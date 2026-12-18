"""View Hall MU with the G1 or Go2 and its walking policy."""
import argparse
import math
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from rcpt_isaacsim.go2 import assets, config, load_walk_policy
from game_controls import KeyboardDrive


def mujoco_walk_cases(spawn):
    """Mirror the independently reset cases in environments/hall_mu/run.py."""
    return (
        ('stand', spawn, (0., 0., 0.), 3.),
        ('main_aisle', (17.8, 8.3, -math.pi / 2), (.22, 0., 0.), 6.),
        ('lounge_aisle', (12.8, 11., math.pi), (.20, 0., 0.), 5.),
        ('cafe_approach', (4.6, 2.8, math.pi), (.20, 0., 0.), 4.),
    )


def operate(app, robot_asset, args):
    import carb
    import numpy as np
    import omni.usd
    import torch
    from isaacsim.core.api import World
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
    from omni.physx.bindings._physx import ContactEventType
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

    from build_scene import camera
    from camera import FollowCamera

    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(HERE / 'hall.usdc')):
        raise RuntimeError('Could not open hall.usdc')
    for _ in range(3):
        app.update()
    stage = ctx.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    if args.mapping_02:
        from mapping_replay import replay
        replay(app, stage, robot_asset, args.validate)
        return
    spawn = np.array(stage.GetDefaultPrim().GetCustomDataByKey('hall:go2Spawn'))
    go2 = args.robot == 'go2'
    if go2:
        profile = config()
        robot_prim = UsdGeom.Xform.Define(stage, '/World/Go2')
        robot_prim.GetPrim().GetReferences().AddReference(str(robot_asset))
        base = '/World/Go2/base'
    else:
        import yaml
        from g1_asset import POLICY, add_g1

        profile = yaml.safe_load((POLICY / 'g1.yaml').read_text())
        robot_prim = add_g1(stage)
        base = '/World/G1/pelvis'
    dt = profile['simulation_dt']
    initial_height = profile.get('initial_height_m', .793)
    effort_limits = np.array(profile['effort_limits'])
    joint_names = profile['joints']
    min_height_limit = profile.get('fall_height_m', .4)
    robot_path = str(robot_prim.GetPath())
    robot_prim.ClearXformOpOrder()
    # The unposed asset initially has straight legs. Clear the ground until the policy pose is set.
    robot_prim.AddTranslateOp().Set(Gf.Vec3d(*spawn[:2], .65 if go2 else .2))
    robot_prim.AddRotateZOp().Set(math.degrees(spawn[2]))
    art = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(base))
    art.CreateEnabledSelfCollisionsAttr(False)
    art.CreateSolverPositionIterationCountAttr(12)
    art.CreateSolverVelocityIterationCountAttr(4)
    for link in robot_prim.GetPrim().GetChildren():
        collider = link.GetChild('collisions')
        if collider and collider.IsInstance():
            collider.SetInstanceable(False)

    floor_material = UsdShade.Material.Define(stage, '/World/Lights/ContactMaterial')
    friction = UsdPhysics.MaterialAPI.Apply(floor_material.GetPrim())
    friction.CreateStaticFrictionAttr(1.)
    friction.CreateDynamicFrictionAttr(.9)
    friction.CreateRestitutionAttr(0.)
    colliders, robot_colliders = set(), set()
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        is_robot = path.startswith(robot_path + '/')
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            collider = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            collider.CreateContactOffsetAttr(.004)
            collider.CreateRestOffsetAttr(0.)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(floor_material, materialPurpose='physics')
            if is_robot:
                robot_colliders.add(PhysicsSchemaTools.sdfPathToInt(path))
            elif path != '/World/Collision/floor' and 'recess_floor' not in path:
                colliders.add(PhysicsSchemaTools.sdfPathToInt(path))
        if is_robot and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
            if go2:
                rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                rigid.CreateMaxDepenetrationVelocityAttr(1.)
                rigid.CreateLinearDampingAttr(0.)
                rigid.CreateAngularDampingAttr(0.)
        if is_robot and prim.IsA(UsdPhysics.RevoluteJoint):
            joint = PhysxSchema.PhysxJointAPI.Apply(prim)
            joint.CreateArmatureAttr(0. if go2 else .01)
            joint.CreateJointFrictionAttr(0.)
            if go2:
                joint.CreateMaxJointVelocityAttr(math.degrees(profile['motor_speed_limit']))
            state = PhysxSchema.JointStateAPI.Apply(prim, 'angular')
            i = joint_names.index(prim.GetName())
            state.CreatePositionAttr(math.degrees(profile['default_angles'][i]))
            state.CreateVelocityAttr(0.)

    hits = set()

    def contacts(headers, _data):
        for event in headers:
            a, b = event.collider0, event.collider1
            if a in colliders:
                a, b = b, a
            if a in robot_colliders and b in colliders and event.type != ContactEventType.CONTACT_LOST:
                hits.add(str(PhysicsSchemaTools.intToSdfPath(b)))

    simulation = get_physx_simulation_interface()
    subscription = simulation.subscribe_contact_report_events(contacts)
    steps_per_action = profile['control_decimation']
    path = '/World/Cameras/Follow'
    follow_view = camera(stage, path, (17.8, 10., 1.05), (17.8, 8.3, .37), 49.)
    transform = follow_view.GetOrderedXformOps()[0]
    mount = stage.GetDefaultPrim().GetCustomDataByKey('hall:cameraMount') if go2 else (.19, 0., .50)
    onboard = base + '/FrontCamera'
    camera(stage, onboard, mount, (mount[0]+1., mount[1], mount[2]),
           stage.GetDefaultPrim().GetCustomDataByKey('hall:cameraFovy') if go2 else 60.)
    tracking_views = (path, onboard, '/World/Cameras/hall_front')
    world = World(stage_units_in_meters=1., physics_dt=dt, rendering_dt=1/25, physics_prim_path='/World/Physics')
    world.reset()

    robot = world.physics_sim_view.create_articulation_view(base)
    if robot.count != 1:
        raise RuntimeError(f'PhysX did not load the {args.robot} articulation')
    names = list(robot.shared_metatype.dof_names)
    order = [names.index(name) for name in joint_names]
    inverse = np.argsort(order)
    home = np.asarray(profile['default_angles'], dtype=np.float32)
    ids = np.array([0], dtype=np.int32)

    def reset(start):
        x, y, yaw = start
        pose = np.array([[x, y, initial_height, 0., 0.,
                          math.sin(yaw/2), math.cos(yaw/2)]], dtype=np.float32)
        robot.set_dof_positions(home[inverse][None, :], ids)
        robot.set_dof_velocities(np.zeros((1, 12), dtype=np.float32), ids)
        robot.set_root_transforms(pose, ids)
        robot.set_root_velocities(np.zeros((1, 6), dtype=np.float32), ids)

    torch.set_num_threads(1)
    actor = load_walk_policy() if go2 else torch.jit.load(str(POLICY / 'motion.pt'), map_location='cpu').eval()
    user_command = np.zeros(3)
    viewport = get_active_viewport() if not args.validate or args.capture else None
    if viewport is None and (not args.validate or args.capture):
        raise RuntimeError('Isaac Sim did not provide a viewport')
    query = get_physx_scene_query_interface()

    def camera_clearance(origin, direction, radius):
        distance = radius

        def hit(candidate):
            nonlocal distance
            if candidate.collision.startswith(('/World/Collision/', '/World/Objects/')) and 'floor' not in candidate.collision:
                distance = min(distance, max(.05, candidate.distance-.07))
            return True

        query.raycast_all(origin.tolist(), direction.tolist(), radius+.07, hit)
        return distance
    if viewport:
        viewport.camera_path = path
        viewport.resolution = (1280, 720) if args.capture else (1920, 1080)
        viewport.fill_frame = False
        for guide in ('grid', 'axis'):
            carb.settings.get_settings().set_bool(f'/persistent/app/viewport/{viewport.id}/guide/{guide}/visible', False)

    if not args.validate:
        import omni.appwindow
        input_api = carb.input.acquire_input_interface()
        app_window = omni.appwindow.get_default_app_window()
        keyboard = app_window.get_keyboard()
        commands = {'W': (.25, 0, 0), 'S': (-.20, 0, 0), 'A': (0, .20, 0),
                    'D': (0, -.20, 0), 'Q': (0, 0, .4), 'E': (0, 0, -.4), 'SPACE': (0, 0, 0)}
        if args.game_controls:
            drive = KeyboardDrive(args.robot)

        def on_key(event):
            if event.type == carb.input.KeyboardEventType.KEY_PRESS:
                name = event.input.name
                if name in commands and not args.demo and not args.game_controls:
                    user_command[:] = commands[name]
                elif name == 'C':
                    active = str(viewport.camera_path)
                    index = tracking_views.index(active) if active in tracking_views else -1
                    viewport.camera_path = tracking_views[(index+1) % len(tracking_views)]
            return True

        keyboard_sub = input_api.subscribe_to_keyboard_events(keyboard, on_key)
        if args.demo:
            print('Demo Hall MU · C cambiar cámara', flush=True)
        elif args.game_controls:
            print('↑/↓ avanzar y retroceder · ←/→ girar · Espacio acelerar · C cambiar cámara', flush=True)
        else:
            print('W/S avanzar · A/D lateral · Q/E girar · Espacio parar · C cambiar cámara', flush=True)

    sim_step = 0

    def walk(start, body_velocity, duration=None):
        nonlocal sim_step
        reset(start)
        hits.clear()
        action = np.zeros(16 if go2 else 12, dtype=np.float32)
        target = home.copy()
        if go2:
            tracker = FollowCamera(distance=1.7, target_height=.37, eye_height=1.05,
                                   match_heading=args.game_controls)
        else:
            tracker = FollowCamera(distance=2.25, match_heading=args.game_controls)
            kp = np.asarray(profile['kps'])
            kd = np.asarray(profile['kds'])
        min_height = float('inf')
        step = 0
        step_limit = round(duration / dt) if duration is not None else math.inf
        settle_steps = round(1. / dt)
        frame_start = time.monotonic()
        frame_steps = 20
        next_frame = frame_steps
        while app.is_running() and step < step_limit:
            root = robot.get_root_transforms()[0]
            x, y, z, qx, qy, qz, qw = root
            if not np.isfinite(root).all() or z < min_height_limit:
                raise RuntimeError(f'{args.robot} lost its stance at {step*dt:.2f} s (height {z:.3f} m)')
            min_height = min(min_height, float(z))
            q = robot.get_dof_positions()[0, order]
            speed = robot.get_dof_velocities()[0, order]
            if step % steps_per_action == 0:
                angular = robot.get_root_velocities()[0, 3:]
                omega = Gf.Quatd(float(qw), Gf.Vec3d(float(qx), float(qy), float(qz))).GetInverse().Transform(
                    Gf.Vec3d(*map(float, angular)))
                gravity = [2*(qw*qy-qx*qz), -2*(qw*qx+qy*qz), 2*(qx*qx+qy*qy)-1]
                command = body_velocity
                if duration is not None and step < settle_steps:
                    command = (0., 0., 0.)
                if go2:
                    features = (np.array(omega)*profile['angular_velocity_scale'], gravity,
                                np.array(command)*profile['command_scale'], q-home,
                                speed*profile['joint_velocity_scale'], action)
                else:
                    phase = math.tau * ((step * dt) % .8) / .8
                    features = (np.array(omega)*profile['ang_vel_scale'], gravity,
                                np.array(command)*profile['cmd_scale'], (q-home)*profile['dof_pos_scale'],
                                speed*profile['dof_vel_scale'], action, (math.sin(phase), math.cos(phase)))
                obs = np.concatenate(features).astype(np.float32)
                with torch.inference_mode():
                    prediction = actor(torch.from_numpy(obs[None, :])).numpy().reshape(action.shape)
                if not np.isfinite(prediction).all():
                    raise RuntimeError(f'{args.robot} walking policy produced a non-finite action')
                if go2:
                    action[:] = np.clip(prediction, -100., 100.)
                    limit = profile['target_step_limit']
                    target += np.clip(home+profile['action_scale']*action[:12]-target, -limit, limit)
                    kp = np.repeat(np.clip(profile['stiffness']+profile['stiffness_scale']*action[12:],
                                           *profile['stiffness_range']), 3)
                    kd = profile['damping_scale']*np.sqrt(kp)
                else:
                    action[:] = prediction
                    target[:] = home + profile['action_scale']*action
            effort = kp*(target-q)-kd*speed
            if not go2:
                effort -= .001*speed + .1*np.sign(speed)
            torque = np.clip(effort, -effort_limits, effort_limits)
            robot.set_dof_actuation_forces(torque[inverse][None, :].astype(np.float32), ids)
            # Match the policy's clock directly. Isaac Sim 4.5 can report its
            # 60 Hz fallback when the SimulationManager opens a baked stage.
            simulation.simulate(dt, sim_step*dt)
            simulation.fetch_results()
            step += 1
            sim_step += 1
            if viewport and not args.validate and (step == next_frame or step == step_limit):
                x, y, _, qx, qy, qz, qw = robot.get_root_transforms()[0]
                yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
                eye, focus = tracker.view((x, y, yaw), camera_clearance, dt=frame_steps*dt)
                transform.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*focus),
                                                     Gf.Vec3d(0, 0, 1)).GetInverse())
                world.render()
                if args.game_controls:
                    user_command[:] = drive.command()
                remaining = frame_start + 20*dt - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                now = time.monotonic()
                if args.game_controls:
                    # Preserve the physics clock when RTX renders below 25 FPS.
                    frame_steps = max(20, round(min(now - frame_start, .25) / dt))
                next_frame = step + frame_steps
                frame_start = now
        if step != step_limit:
            return False
        delta = robot.get_root_transforms()[0, :2] - np.array(start[:2])
        forward = float(delta @ [math.cos(start[2]), math.sin(start[2])])
        lateral = float(delta @ [-math.sin(start[2]), math.cos(start[2])])
        print(f'{duration:.0f} s, avance={forward:.3f} m, deriva lateral={lateral:.3f} m, '
              f'altura mínima={min_height:.3f} m, contactos={sorted(hits)}', flush=True)
        minimum = .5 * body_velocity[0] * (duration - 1.)
        if hits or (body_velocity[0] > 0 and forward < minimum) or abs(lateral) > .35:
            raise RuntimeError('The Hall MU walking test failed')
        return True

    try:
        if args.demo or args.validate:
            cases = mujoco_walk_cases(spawn) if go2 else (('main_aisle', spawn, (.25, 0., 0.), 6.),)
            for name, start, command, duration in cases:
                print(name, flush=True)
                if not walk(start, command, duration):
                    return
            if args.demo:
                print('Demo terminada · C cambiar cámara', flush=True)
                while app.is_running():
                    world.render()
        else:
            walk(spawn, user_command)
        if args.capture:
            args.capture.mkdir(parents=True, exist_ok=True)
            for view in ('hall_front', 'hall_bleachers', 'hall_cafe'):
                viewport.camera_path = '/World/Cameras/' + view
                for _ in range(24):
                    world.render()
                output = args.capture / (view+'.png')
                capture_viewport_to_file(viewport, str(output))
                for _ in range(32):
                    world.render()
                    if output.is_file() and output.stat().st_size:
                        break
                else:
                    raise RuntimeError(f'Could not capture {view}')
    finally:
        if not args.validate:
            input_api.unsubscribe_to_keyboard_events(keyboard, keyboard_sub)
            if args.game_controls:
                drive.close()
        subscription.unsubscribe()
        world.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', choices=('g1', 'go2'), default='go2')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--game-controls', action='store_true', help='drive with held arrow keys and a chase camera')
    mode.add_argument('--demo', action='store_true', help='show the four MuJoCo Hall MU walk cases in the viewer')
    mode.add_argument('--mapping-02', action='store_true', help='replay the recorded Go2 mapping pass 02')
    parser.add_argument('--validate', action='store_true', help='test the walking cases or mapping replay without a window')
    parser.add_argument('--capture', type=Path, help='save three RTX previews during validation')
    args = parser.parse_args()
    if args.mapping_02 and args.robot != 'go2':
        parser.error('--mapping-02 requires --robot go2')
    if args.demo and args.validate:
        parser.error('--demo opens the viewer; use --validate by itself for the walking cases')
    if args.game_controls and args.validate:
        parser.error('--game-controls requires the interactive viewer')
    if args.capture and (not args.validate or args.mapping_02):
        parser.error('--capture requires --validate for the walking cases')
    robot_asset = assets() / 'go2.usd' if args.robot == 'go2' else None
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.validate, 'fast_shutdown': args.validate, 'renderer': 'RaytracedLighting', 'anti_aliasing': 4,
                         'width': 1920, 'height': 1080, 'disable_viewport_updates': args.validate and not args.capture})
    try:
        operate(app, robot_asset, args)
    finally:
        app.close()


if __name__ == '__main__':
    main()
