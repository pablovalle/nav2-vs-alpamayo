"""MuJoCo viewport with held-key driving and a heading-follow camera."""
import math
import time

import glfw
import mujoco
import numpy as np

from .arrows import ArrowDrive


class ChaseCamera:
    def __init__(self, robot, hall=True):
        self.height, self.distance = (.45, 1.7) if robot == 'go2' else (1.05, 2.25)
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.elevation = -17.
        self.camera.distance = self.distance
        self.direction = None
        self.groups = np.array([0, 1, 0, 0, hall, 1], dtype=np.uint8)
        self.hit = np.empty(1, dtype=np.int32)

    def track(self, model, data, dt):
        x, y, _, w, qx, qy, qz = data.qpos[:7]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        target = np.array([x, y, self.height])
        initial = self.direction is None
        gain = 1. if initial else -math.expm1(-dt / .12)
        if initial:
            self.direction = yaw
        self.direction += gain * math.remainder(yaw - self.direction, math.tau)
        self.camera.lookat[:] += gain * (target - self.camera.lookat)
        self.camera.azimuth = math.degrees(self.direction)
        pitch = math.radians(self.camera.elevation)
        ray = np.array([-math.cos(pitch) * math.cos(self.direction),
                        -math.cos(pitch) * math.sin(self.direction), -math.sin(pitch)])
        hit = mujoco.mj_ray(model, data, self.camera.lookat, ray, self.groups, True, -1, self.hit)
        safe = min(self.distance, max(.12, hit - .10)) if hit >= 0. else self.distance
        if initial or safe < self.camera.distance:
            self.camera.distance = safe
        else:
            self.camera.distance += -math.expm1(-dt / .24) * (safe - self.camera.distance)


def drive_viewer(model, data, advance, reset, robot, fast, *, hall=True, sync=None):
    if not glfw.init():
        raise RuntimeError('Could not initialize GLFW for the Hall MU viewer')
    window = None
    context = None
    try:
        glfw.window_hint(glfw.SAMPLES, 4)
        title = 'Hall MU' if hall else 'University'
        window = glfw.create_window(1280, 720, f'{title} · {robot.upper()}', None, None)
        if not window:
            raise RuntimeError('Could not open the Hall MU viewer')
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
        scene = mujoco.MjvScene(model, maxgeom=model.ngeom + 256)
        options = mujoco.MjvOption()
        options.geomgroup[:] = [0, 1, 1, 0, 1, 1] if hall else [1, 1, 1, 0, 0, 1]
        chase = ChaseCamera(robot, hall)
        fixed = mujoco.MjvCamera()
        if hall:
            fixed.type = mujoco.mjtCamera.mjCAMERA_FIXED
            views = (model.camera(f'{robot}_front').id, model.camera('hall_overview').id)
        else:
            fixed.type = mujoco.mjtCamera.mjCAMERA_FREE
            fixed.distance = 6.
            fixed.elevation = -65.
        drive = ArrowDrive(robot)
        mode = 0

        def on_key(window, key, _scan, action, _mods):
            nonlocal mode, chase, drive, fast
            if action != glfw.PRESS:
                return
            if key == glfw.KEY_C:
                mode = (mode + 1) % (3 if hall else 2)
            elif key == glfw.KEY_R and reset is not None:
                reset()
                chase = ChaseCamera(robot, hall)
                drive = ArrowDrive(robot)
            elif key == glfw.KEY_B:
                fast = not fast
            elif key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)

        glfw.set_key_callback(window, on_key)
        controls = '↑/↓ avanzar y retroceder · ←/→ girar · Espacio acelerar · C cámara · B calidad · Esc salir'
        print(controls + (' · R reiniciar' if reset is not None else ''), flush=True)
        keys = (glfw.KEY_UP, glfw.KEY_DOWN, glfw.KEY_LEFT, glfw.KEY_RIGHT, glfw.KEY_SPACE)
        physics_dt = .02
        previous_frame = time.monotonic() - physics_dt
        physics_credit = 0.
        while not glfw.window_should_close(window):
            start = time.monotonic()
            elapsed = min(start - previous_frame, .25)
            previous_frame = start
            glfw.poll_events()
            focused = glfw.get_window_attrib(window, glfw.FOCUSED)
            held = [bool(focused and glfw.get_key(window, key) == glfw.PRESS) for key in keys]
            command = drive.command(*held, now=start)
            # Keep 50 Hz physics ticks even if drawing a frame takes longer.
            physics_credit += elapsed
            while physics_credit >= physics_dt:
                advance(command)
                physics_credit -= physics_dt
            if sync is not None:
                sync()
            chase.track(model, data, elapsed)
            camera = chase.camera
            if mode:
                if hall:
                    fixed.fixedcamid = views[mode - 1]
                else:
                    fixed.lookat[:] = chase.camera.lookat
                camera = fixed
            if hall:
                options.geomgroup[4:6] = 0 if mode == 2 else 1
            mujoco.mjv_updateScene(model, data, options, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
            scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = not fast
            scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = not fast
            width, height = glfw.get_framebuffer_size(window)
            if width and height:
                mujoco.mjr_render(mujoco.MjrRect(0, 0, width, height), scene, context)
                glfw.swap_buffers(window)
            time.sleep(max(0., start + physics_dt - time.monotonic()))
    finally:
        if context is not None:
            context.free()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()
