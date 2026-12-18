"""Deterministic planar motion with MuJoCo contact detection and lidar raycasts."""

import math
from pathlib import Path

import mujoco
import numpy as np

from .furniture import OBJECT_BODY_PREFIX
from .pedestrians import PEDESTRIAN_GROUP, PEDESTRIAN_RADIUS_M, PedestrianMotion
from .scene import SCANNABLE_GROUP, SURVEY_DETAIL_GEOM, SURVEY_DETAIL_GROUP

Pose = tuple[float, float, float]
Velocity = tuple[float, float, float]
BEAMS = 720
ANGLE_STEP = math.tau / BEAMS
ANGLE_MIN = -math.pi
FRONT_BEAMS = round(math.radians(40) / ANGLE_STEP)
FRONT_INDICES = slice(BEAMS // 2 - FRONT_BEAMS, BEAMS // 2 + FRONT_BEAMS + 1)
RANGE_MIN = 0.05
RANGE_MAX = 15.0
LASER_HEIGHT = 0.65
ROBOT_RADIUS_M = 0.32   # the planar model's footprint cylinder and Nav2's robot_radius
WALL_RAYS = 16


class MujocoWorld:
    dt = 0.01  # ROS stepping interval, independent of the articulated world's physics substeps.
    robot_radius_m = ROBOT_RADIUS_M

    def __init__(self, scene: Path, obstacle_xy: tuple[float, float] | None, *, pedestrians=()):
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.steps = 0
        self.velocity: Velocity = (0.0, 0.0, 0.0)
        self.contact_steps = 0
        # ticks touching a person while the robot itself moved (> 0.05 m/s): the robot's doing, unlike a person who
        # walks into a robot standing still
        self.moving_pedestrian_contact_steps = 0
        self.contacts_by_entity = {}
        self._obstacle_id = None if obstacle_xy is None else int(self.model.body('obstacle').mocapid[0])
        self._obstacle_xy = obstacle_xy
        self._angles = ANGLE_MIN + np.arange(BEAMS) * ANGLE_STEP
        self._ray_groups = np.zeros(6, dtype=np.uint8)
        self._environment_groups = {SCANNABLE_GROUP}
        if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, SURVEY_DETAIL_GEOM) >= 0:
            self._environment_groups.add(SURVEY_DETAIL_GROUP)
        self.pedestrians = tuple(PedestrianMotion(self.model, self.data, person) for person in pedestrians)
        if self.pedestrians:
            self._environment_groups.add(PEDESTRIAN_GROUP)
        self._ray_groups[list(self._environment_groups)] = 1
        bodies = self.model.geom_bodyid
        movable = (self.model.body_weldid[bodies] != 0) & (self.model.body_mocapid[bodies] < 0)
        self._robot_geoms = set(np.flatnonzero(movable))
        self.study_contacts = None
        self.study_targets = {}
        self.study_clearance_steps = []
        self._ray_vectors = np.zeros((BEAMS, 3), dtype=np.float64)
        self._hit_ids = np.empty(BEAMS, dtype=np.int32)
        self._distances = np.empty(BEAMS, dtype=np.float64)
        # Walls and objects only (no people), for the pedestrians' wall probes.
        self._wall_groups = self._ray_groups.copy()
        self._wall_groups[PEDESTRIAN_GROUP] = 0
        wall_angles = np.arange(WALL_RAYS) * math.tau / WALL_RAYS
        self._wall_dirs = np.stack([np.cos(wall_angles), np.sin(wall_angles), np.zeros(WALL_RAYS)], axis=1)
        self._wall_ids = np.empty(WALL_RAYS, dtype=np.int32)
        self._wall_dist = np.empty(WALL_RAYS, dtype=np.float64)

    @property
    def pose(self) -> Pose:
        raise NotImplementedError


    def configure_study(self, entities):
        self.study_contacts = set()
        self.study_targets = {name: [] for name in entities}
        self.study_robot_geoms = [
            int(i) for i in sorted(self._robot_geoms)
            if self.model.geom_contype[i] or self.model.geom_conaffinity[i]
        ]
        for geom_id in range(self.model.ngeom):
            if geom_id in self._robot_geoms:
                continue
            if not (self.model.geom_contype[geom_id] or self.model.geom_conaffinity[geom_id]):
                continue
            _, name = self._contact_entity(geom_id)
            if name in self.study_targets:
                self.study_targets[name].append(geom_id)

    def study_clearances(self):
        # mj_step may have integrated qpos after evaluating the last contact list.
        if not any(self.study_targets.values()):
            return {}
        mujoco.mj_kinematics(self.model, self.data)
        result = {}
        for name, targets in self.study_targets.items():
            nearest = (math.inf, '')
            for target in targets:
                for robot in self.study_robot_geoms:
                    distance = mujoco.mj_geomDistance(self.model, self.data, robot, target, 1000.0, None)
                    if distance < nearest[0]:
                        body = self.model.body(int(self.model.geom_bodyid[robot])).name
                        nearest = (distance, body)
            if nearest[0] < 1000.0:
                result[name] = {'distance_m': max(0.0, nearest[0]), 'part': nearest[1]}
        return result

    def capture_study_clearance(self):
        if self.study_targets:
            self.study_clearance_steps.append((float(self.data.time), self.study_clearances()))

    def _environment_contacts(self):
        groups = self.model.geom_group
        for contact in self.data.contact:
            a, b = contact.geom1, contact.geom2
            if contact.dist >= 0:
                continue
            if b in self._robot_geoms and a not in self._robot_geoms:
                a, b = b, a
            if a not in self._robot_geoms or b in self._robot_geoms:
                continue
            if self.study_contacts is not None:
                kind, entity = self._contact_entity(b)
                body = self.model.body(int(self.model.geom_bodyid[a])).name
                self.study_contacts.add((kind, entity, body))
            if groups[b] in self._environment_groups:
                yield b

    def _environment_contact(self) -> bool:
        return next(self._environment_contacts(), None) is not None

    def _contact_entity(self, geom_id):
        geom = self.model.geom(geom_id)
        body_name = self.model.body(int(geom.bodyid[0])).name
        if body_name.startswith(OBJECT_BODY_PREFIX):
            return 'object', body_name.removeprefix(OBJECT_BODY_PREFIX)
        if self.model.geom_group[geom_id] == PEDESTRIAN_GROUP:
            return 'pedestrian', body_name.removeprefix('pedestrian_').removesuffix('_body')
        if geom.name == 'obstacle_cylinder':
            return 'object', 'obstacle'
        return 'environment', geom.name or f'geom-{geom_id}'

    def _record_contact_step(self, contacts):
        """Count one tick overall, and one per entity touched within that tick."""
        if not contacts:
            return
        self.contact_steps += 1
        if self.contact_motion_speed() > 0.05 and any(
                self.model.geom_group[geom] == PEDESTRIAN_GROUP for geom in contacts):
            self.moving_pedestrian_contact_steps += 1
        first_times = {}
        for geom, time_s in contacts.items():
            entity = self._contact_entity(geom)
            first_times[entity] = min(time_s, first_times.get(entity, time_s))
        for (kind, identifier), time_s in first_times.items():
            record = self.contacts_by_entity.setdefault(
                (kind, identifier),
                {'type': kind, 'id': identifier, 'first_contact_sim_s': round(time_s, 6), 'contact_steps': 0},
            )
            record['contact_steps'] += 1

    def simulation_report(self):
        contacts = sorted(self.contacts_by_entity.values(), key=lambda row: row['first_contact_sim_s'])
        first = contacts[0] if contacts else {}
        return {
            'contact_steps': self.contact_steps,
            'moving_pedestrian_contact_steps': self.moving_pedestrian_contact_steps,
            'first_contact_sim_s': first.get('first_contact_sim_s'),
            'first_contact_entity': first.get('id'),
            'first_contact_type': first.get('type'),
            'contacts_by_entity': contacts,
            'completed_pedestrian_ids': [person.id for person in self.pedestrians if person.completed],
            # Closest gap between the robot's footprint and each person's capsule (negative = overlap), when each
            # finished their route, and how far the walking ones walked (a detour shows as extra distance).
            'pedestrians': [{'id': person.id,
                             'min_clearance_m': None if math.isinf(person.min_clearance_m)
                             else round(person.min_clearance_m, 3),
                             'completed_sim_s': None if person.completed_s is None else round(person.completed_s, 2),
                             'walked_m': round(person.walker.walked_m, 2) if person.walker else None}
                            for person in self.pedestrians],
        }

    def _advance_pedestrians(self, time_s):
        if not self.pedestrians:
            return False
        position = self.pose[:2]
        moved = False
        for person in self.pedestrians:
            moved |= person.advance(time_s, position, self)
            clearance = self.clearance_to_point(person.position) - PEDESTRIAN_RADIUS_M
            person.min_clearance_m = min(person.min_clearance_m, clearance)
            if person.completed and person.completed_s is None:
                person.completed_s = time_s
        return moved

    def clearance_to_point(self, point):
        return math.dist(self.pose[:2], point) - self.robot_radius_m

    def contact_motion_speed(self):
        return math.hypot(self.velocity[0], self.velocity[1])

    def wall_points(self, xy, exclude_body, reach):
        """Nearest walls and objects around a point at waist height: a ray fan, one hit per ray within `reach`."""
        origin = np.array([xy[0], xy[1], 1.0])
        mujoco.mj_multiRay(self.model, self.data, origin, self._wall_dirs.ravel(), self._wall_groups, True,
                           exclude_body, self._wall_ids, self._wall_dist, WALL_RAYS, reach)
        return [(xy[0] + d * u[0], xy[1] + d * u[1]) for d, u in zip(self._wall_dist, self._wall_dirs) if 0 <= d <= reach]

    @property
    def pedestrians_completed(self):
        return sum(person.completed for person in self.pedestrians)

    def set_obstacle(self, enabled: bool) -> None:
        if self._obstacle_id is None:
            raise ValueError('This scene has no movable obstacle')
        position = self.data.mocap_pos[self._obstacle_id]
        previous = position.copy()
        position[:] = (*self._obstacle_xy, 0.0 if enabled else -5.0)
        mujoco.mj_forward(self.model, self.data)
        if self._environment_contact():
            position[:] = previous
            mujoco.mj_forward(self.model, self.data)
            raise ValueError('the obstacle would overlap the robot')

    def raycast(self, origin, directions, hit_ids, distances, max_range, *, exclude_robot=False):
        # Match PhysX's environment-only ray queries. Filtering the first hit
        # afterwards cannot recover a wall hidden by the sensor's own housing.
        # Groups only filter the query; restore them before physics or rendering.
        robot_ids=np.fromiter(self._robot_geoms,dtype=np.int32) if exclude_robot else np.empty(0,dtype=np.int32)
        original=self.model.geom_group[robot_ids].copy()
        if len(robot_ids):
            unused=np.flatnonzero(self._ray_groups==0)
            if not len(unused):raise RuntimeError('No excluded geometry group for environment-only sensor rays')
            self.model.geom_group[robot_ids]=unused[0]
        try:
            mujoco.mj_multiRay(self.model, self.data, origin, directions.ravel(), self._ray_groups,
                               True, -1, hit_ids, distances, len(directions), max_range)
        finally:
            self.model.geom_group[robot_ids]=original

    def sensor_raycast(self, origin, directions, hit_ids, distances, max_range, robot):
        """Environment rays remain occluded by collidable robot surfaces.

        Closed emitter proxies have a bounded, declared optical aperture. Ray
        materials are separate from visibility: transparent collision proxies
        are still opaque. All model attributes are restored before stepping.
        """
        from rcpt_common.sensor_occlusion import APERTURE_M, aperture_hit
        robot_ids=np.array(sorted(self._robot_geoms),dtype=np.int32)
        groups=self.model.geom_group.copy()
        materials=self.model.geom_matid.copy();rgba=self.model.geom_rgba.copy()
        # Full 3D LiDAR uses physical environment surfaces, including the floor.
        # Legacy planar scan/oracle groups are deliberately not reused here.
        included,excluded=1,0
        mask=np.zeros(6,dtype=np.uint8);mask[included]=1
        collidable=(self.model.geom_contype!=0)|(self.model.geom_conaffinity!=0)
        environment=collidable.copy();environment[robot_ids]=False
        self.model.geom_group[:]=np.where(environment,included,excluded)
        self.model.geom_matid[collidable]=-1;self.model.geom_rgba[collidable,3]=1.
        try:
            mujoco.mj_multiRay(self.model,self.data,origin,directions.ravel(),mask,True,-1,
                hit_ids,distances,len(directions),max_range)
        except BaseException:
            self.model.geom_group[:]=groups;self.model.geom_matid[:]=materials;self.model.geom_rgba[:]=rgba
            raise
        self.model.geom_group[:]=excluded
        self.model.geom_group[robot_ids[collidable[robot_ids]]]=included
        apertures=blocked=0
        try:
            # mj_multiRay's body broad-phase missed near self-geometries in the
            # asymmetric-body regression. Single rays test robot colliders only;
            # the environment stays batched and the physical model is unchanged.
            one=np.empty(1,dtype=np.int32)
            for index,direction in enumerate(directions):
                own=mujoco.mj_ray(self.model,self.data,origin,direction,mask,True,-1,one)
                geom=int(one[0])
                if geom<0:continue
                name=self.model.geom(geom).name+'/'
                if int(self.model.geom_type[geom])==7:name+=self.model.mesh(int(self.model.geom_dataid[geom])).name
                if aperture_hit(robot,name,float(own)):
                    own=mujoco.mj_ray(self.model,self.data,origin+APERTURE_M*direction,
                        direction,mask,True,-1,one)
                    geom=int(one[0]);own=own+APERTURE_M if own>=0 else -1.
                    apertures+=1
                if own>=0 and own<=max_range and (distances[index]<0 or own<distances[index]):
                    hit_ids[index]=geom;distances[index]=-1.;blocked+=1
            self.sensor_occlusion=dict(rays=len(directions),robot_blocked=blocked,
                                       aperture_requeries=apertures,optical_aperture_m=APERTURE_M)
        finally:
            self.model.geom_group[:]=groups
            self.model.geom_matid[:]=materials
            self.model.geom_rgba[:]=rgba

    def scan(self) -> np.ndarray:
        x, y, yaw = self.pose
        origin = np.array([x, y, LASER_HEIGHT])
        angles = self._angles + yaw
        self._ray_vectors[:, 0] = np.cos(angles)
        self._ray_vectors[:, 1] = np.sin(angles)
        self.raycast(origin, self._ray_vectors, self._hit_ids, self._distances, RANGE_MAX)
        valid = (self._distances >= RANGE_MIN) & (self._distances <= RANGE_MAX)
        return np.where(valid, self._distances, np.inf)


class PlanarWorld(MujocoWorld):
    def __init__(self, scene: Path, start: Pose, obstacle_xy: tuple[float, float], *, pedestrians=()):
        super().__init__(scene, obstacle_xy, pedestrians=pedestrians)
        self.data.qpos[:] = start
        mujoco.mj_forward(self.model, self.data)
        if self._environment_contact():
            raise ValueError('the start pose puts the simulated footprint inside a wall')

    @property
    def pose(self) -> Pose:
        x, y, yaw = self.data.qpos
        return float(x), float(y), float(yaw)

    def step(self, velocity: Velocity) -> None:
        vx, vy, wz = velocity
        self.steps += 1
        self.data.time = self.steps * self.dt
        self.velocity = velocity
        pedestrians_moved = self._advance_pedestrians(self.data.time)
        if not any(velocity):
            self.data.qvel[:] = 0.0
            if pedestrians_moved:
                mujoco.mj_forward(self.model, self.data)
            self._record_contact_step(dict.fromkeys(self._environment_contacts(), self.data.time))
            self.capture_study_clearance()
            return

        x, y, yaw = old_pose = self.pose
        heading = yaw + wz * self.dt / 2
        dx = vx * math.cos(heading) - vy * math.sin(heading)
        dy = vx * math.sin(heading) + vy * math.cos(heading)
        self.data.qpos[:] = (x + dx * self.dt, y + dy * self.dt, math.remainder(yaw + wz * self.dt, math.tau))
        self.data.qvel[:] = (dx, dy, wz)
        mujoco.mj_forward(self.model, self.data)
        contacts = dict.fromkeys(self._environment_contacts(), self.data.time)
        if contacts:
            # The planar model holds position at contact. Count each rejected step for the validation runner.
            self._record_contact_step(contacts)
            self.data.qpos[:] = old_pose
            self.data.qvel[:] = 0.0
            self.velocity = (0.0, 0.0, 0.0)
            mujoco.mj_forward(self.model, self.data)
        self.capture_study_clearance()
