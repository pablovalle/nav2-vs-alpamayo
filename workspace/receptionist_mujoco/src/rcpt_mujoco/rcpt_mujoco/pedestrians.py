"""Stationary and walking pedestrians with LiDAR and replay geometry."""

from bisect import bisect_right
import math
import xml.etree.ElementTree as ET

from .social_force import Agent, Walker
from .suite import Pedestrian

PEDESTRIAN_GROUP = 3
PEDESTRIAN_RADIUS_M = 0.23
LIMBS = (
    ('left_arm', 0.204, 1.36, -0.72),
    ('right_arm', -0.204, 1.36, 0.72),
    ('left_leg', 0.096, 0.86, 1.0),
    ('right_leg', -0.096, 0.86, -1.0),
)


def _body_name(person, part):
    return f'pedestrian_{person.id}_{part}'


def _values(values):
    return ' '.join(f'{v:.8g}' for v in values)


def _orientation(yaw, pitch=0.0):
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    u, v = math.cos(pitch / 2), math.sin(pitch / 2)
    return c * u, -s * v, c * v, s * u


def _limb_position(x, y, yaw, offset, height):
    return x - math.sin(yaw) * offset, y + math.cos(yaw) * offset, height


def _initial_heading(waypoints):
    return next((math.atan2(b.y_m - a.y_m, b.x_m - a.x_m)
                 for a, b in zip(waypoints, waypoints[1:]) if (a.x_m, a.y_m) != (b.x_m, b.y_m)), 0.0)


def add_pedestrians(world, pedestrians):
    """Compile the avatar and the collision shape. Mocap bodies leave the G1 joints intact."""
    skin, hair = '0.76 0.53 0.39 1', '0.16 0.11 0.09 1'
    shirt, trousers = '0.14 0.51 0.57 1', '0.18 0.22 0.30 1'

    def visual(parent, shape, rgba, **geometry):
        ET.SubElement(parent, 'geom', type=shape, rgba=rgba, group='1', contype='0', conaffinity='0', **geometry)

    for person in pedestrians:
        route = person.walk.route if person.walk else person.waypoints
        start = person.pose or route[0]
        yaw = math.radians(person.pose.yaw_deg) if person.pose else _initial_heading(route)
        orientation = _values(_orientation(yaw))
        body = ET.SubElement(world, 'body', name=_body_name(person, 'body'), mocap='true',
                             pos=_values((start.x_m, start.y_m, 0)), quat=orientation)
        ET.SubElement(body, 'geom', name=_body_name(person, 'capsule'), type='capsule',
                      fromto='0 0 0.25 0 0 1.44', size=str(PEDESTRIAN_RADIUS_M), group=str(PEDESTRIAN_GROUP),
                      contype='1', conaffinity='1', rgba='0.17 0.73 0.57 0.55')
        visual(body, 'ellipsoid', shirt, pos='0 0 1.18', size='0.142 0.188 0.272')
        visual(body, 'ellipsoid', trousers, pos='0 0 0.91', size='0.122 0.167 0.117')
        visual(body, 'cylinder', skin, pos='0 0 1.43', size='0.047 0.072')
        visual(body, 'ellipsoid', skin, pos='0 0 1.59', size='0.106 0.096 0.136')
        visual(body, 'ellipsoid', hair, pos='-0.018 0 1.679', size='0.099 0.095 0.060')
        visual(body, 'ellipsoid', skin, pos='0.103 0 1.58', size='0.023 0.025 0.025')
        for side in (-1, 1):
            visual(body, 'sphere', hair, pos=f'0.09 {side * 0.045} 1.62', size='0.009')
        for name, offset, height, _ in LIMBS:
            limb = ET.SubElement(world, 'body', name=_body_name(person, name), mocap='true',
                                 pos=_values(_limb_position(start.x_m, start.y_m, yaw, offset, height)),
                                 quat=orientation)
            if name.endswith('arm'):
                visual(limb, 'capsule', shirt, fromto='0 0 0 0 0 -0.24', size='0.054')
                visual(limb, 'capsule', skin, fromto='0 0 -0.24 0.025 0 -0.49', size='0.038')
                visual(limb, 'ellipsoid', skin, pos='0.035 0 -0.515', size='0.04 0.033 0.055')
            else:
                visual(limb, 'capsule', trousers, fromto='0 0 0 0 0 -0.37', size='0.073')
                visual(limb, 'capsule', trousers, fromto='0 0 -0.37 0 0 -0.75', size='0.056')
                visual(limb, 'ellipsoid', '0.12 0.13 0.17 1', pos='0.044 0 -0.798', size='0.112 0.055 0.052')


class PedestrianMotion:
    """Hold a pose, interpolate a timed walk, pace the robot along a lane, or walk a route reacting to the robot."""

    def __init__(self, model, data, person: Pedestrian):
        self.data = data
        self.id = person.id
        self.body_id = int(model.body(_body_name(person, 'body')).id)
        self.body = int(model.body(_body_name(person, 'body')).mocapid[0])
        self.walker = None
        self.min_clearance_m = math.inf
        self.completed_s = None
        if person.walk:
            self.walker = Walker([(p.x_m, p.y_m, p.wait_s) for p in person.walk.route], person.walk.speed_mps,
                                 react_to_robot=person.walk.react_to_robot)
            self._walls = []
        self.limbs = tuple(int(model.body(_body_name(person, part)).mocapid[0]) for part, *_ in LIMBS)
        self.route = person.waypoints
        self.times = tuple(waypoint.time_s for waypoint in self.route)
        self.trigger = person.trigger
        self.follow = person.follow
        self.progress_m = 0.0
        self.last_update_s = 0.0
        self.started_at = None if self.trigger else 0.0
        self.completed = False
        self.headings = []
        self.distances = [0.0]
        yaw = _initial_heading(self.route)
        for a, b in zip(self.route, self.route[1:]):
            dx, dy = b.x_m - a.x_m, b.y_m - a.y_m
            if dx or dy:
                yaw = math.atan2(dy, dx)
            self.headings.append(yaw)
            self.distances.append(self.distances[-1] + math.hypot(dx, dy))

    @property
    def position(self):
        x, y, _ = self.data.mocap_pos[self.body]
        return float(x), float(y)

    def agent(self):
        """This person as seen by other walkers."""
        velocity = self.walker.velocity if self.walker else (0.0, 0.0)
        return Agent(self.position, velocity, PEDESTRIAN_RADIUS_M)

    def advance(self, time_s, robot_xy, world=None):
        if self.walker:
            return self._walk(time_s, robot_xy, world)
        if not self.route or self.completed:
            return False
        if self.started_at is None:
            trigger = self.trigger
            if math.dist(robot_xy, (trigger.x_m, trigger.y_m)) > trigger.radius_m:
                return False
            self.started_at = time_s
            self.last_update_s = time_s

        if self.follow:
            self._follow_robot(time_s, robot_xy)
        else:
            self._walk_route(time_s)
        return True

    def _walk_route(self, time_s):
        elapsed = time_s - self.started_at
        self.completed = elapsed + 1e-9 >= self.times[-1]
        i = min(bisect_right(self.times, elapsed) - 1, len(self.route) - 2)
        start, end = self.route[i:i + 2]
        fraction = 1.0 if self.completed else (elapsed - start.time_s) / (end.time_s - start.time_s)
        x = start.x_m + fraction * (end.x_m - start.x_m)
        y = start.y_m + fraction * (end.y_m - start.y_m)
        yaw = self.headings[i]
        walk_distance = self.distances[i + 1] - self.distances[i]
        if walk_distance and not self.completed:
            distance = self.distances[i] + fraction * walk_distance
            ramp = min(1.0, (elapsed - start.time_s) / 0.22, (end.time_s - elapsed) / 0.22)
            swing = 0.28 * ramp * math.sin(math.tau * distance / 0.72)
        else:
            swing = 0.0
        self._set_pose(x, y, yaw, swing)

    def _follow_robot(self, time_s, robot_xy):
        start = self.route[0]
        yaw = self.headings[0]
        dx, dy = math.cos(yaw), math.sin(yaw)
        robot_progress = (robot_xy[0] - start.x_m) * dx + (robot_xy[1] - start.y_m) * dy
        target = min(self.distances[-1], robot_progress + self.follow.lead_m)
        step = max(0.0, min(target - self.progress_m, self.follow.max_speed_mps * (time_s - self.last_update_s)))
        self.progress_m += step
        self.last_update_s = time_s
        self.completed = self.progress_m >= self.distances[-1] - 1e-9
        swing = 0.28 * math.sin(math.tau * self.progress_m / 0.72) if step and not self.completed else 0.0
        self._set_pose(start.x_m + self.progress_m * dx, start.y_m + self.progress_m * dy, yaw, swing)

    def _walk(self, time_s, robot_xy, world):
        if self.started_at is None:
            trigger = self.trigger
            if math.dist(robot_xy, (trigger.x_m, trigger.y_m)) > trigger.radius_m:
                return False
            self.started_at = time_s
            self.last_update_s = time_s - 0.01
        if self.completed:
            return False
        robot, others = None, []
        if world is not None:
            x, y, yaw = world.pose
            vx, vy, _ = world.velocity
            c, s = math.cos(yaw), math.sin(yaw)
            robot = Agent((x, y), (c * vx - s * vy, s * vx + c * vy), world.robot_radius_m)
            others = [person.agent() for person in world.pedestrians if person is not self]
            if world.steps % 5 == 0:   # walls at 20 Hz: a short ray fan around the person
                self._walls = world.wall_points(self.position, self.body_id, self.walker.p.wall_probe_m)
        walker = self.walker
        walker.step(time_s, min(0.05, max(1e-3, time_s - self.last_update_s)), robot=robot, others=others,
                    walls=self._walls)
        self.last_update_s = time_s
        if walker.completed and not self.completed:
            self.completed, self.completed_s = True, time_s
        speed = math.hypot(*walker.velocity)
        swing = 0.28 * min(1.0, speed / 0.6) * math.sin(math.tau * walker.walked_m / 0.72) if speed > 0.05 else 0.0
        self._set_pose(*walker.position, walker.yaw, swing)
        return True

    def _set_pose(self, x, y, yaw, swing):
        self.data.mocap_pos[self.body] = x, y, 0
        self.data.mocap_quat[self.body] = _orientation(yaw)
        for index, (_, offset, height, scale) in zip(self.limbs, LIMBS):
            self.data.mocap_pos[index] = _limb_position(x, y, yaw, offset, height)
            self.data.mocap_quat[index] = _orientation(yaw, swing * scale)
