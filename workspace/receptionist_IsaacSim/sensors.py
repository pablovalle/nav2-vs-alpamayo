"""Filter PhysX ray hits and contact pairs against the scenario collision groups."""
import base64

import numpy as np
from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
from omni.physx.bindings._physx import ContactEventType
from pxr import PhysicsSchemaTools


class Sensors:
    def __init__(self, stage, actors, *, robot_path='/World/G1', study=False, hall=False):
        self.query = get_physx_scene_query_interface()
        from pxr import Usd, UsdPhysics

        self.scannable = actors.scannable.copy()
        self.robot = set()
        self.study = study
        self.parts = {}
        self.colliders = {}
        self.architecture = set()
        robot_prefix = robot_path + '/'
        for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            path = str(prim.GetPath())
            if path.startswith(robot_prefix):
                identifier = PhysicsSchemaTools.sdfPathToInt(path)
                self.robot.add(identifier)
                self.parts[identifier] = path.removeprefix(robot_prefix)
            elif (prim.GetAttribute('receptionist:scan').Get() or
                  (hall and path.startswith(('/World/Collision/', '/World/Objects/')) and
                   'floor' not in path.lower())):
                self.architecture.add(path)
                self.scannable[path] = ('environment', prim.GetName())
            if study and not path.startswith(robot_prefix):
                self.colliders[PhysicsSchemaTools.sdfPathToInt(path)] = (
                    'environment', prim.GetName())
        self.environment = {PhysicsSchemaTools.sdfPathToInt(path): index for path, index in self.scannable.items()}
        self.active = {}
        self.touched = set()
        self.study_active = {}
        self.study_touched = set()
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self.contacts)

    def contacts(self, headers, _data):
        for event in headers:
            a, b = event.collider0, event.collider1
            if b in self.robot:
                a, b = b, a
            if self.study and a in self.robot and b in self.colliders:
                if event.type == ContactEventType.CONTACT_LOST:
                    self.study_active.pop((a, b), None)
                else:
                    entity = (*self.environment.get(b, self.colliders[b]), self.parts[a])
                    self.study_active[a, b] = entity
                    self.study_touched.add(entity)
            if a not in self.robot or b not in self.environment:
                continue
            if event.type == ContactEventType.CONTACT_LOST:
                self.active.pop((a, b), None)
            else:
                self.active[a, b] = self.environment[b]
                self.touched.add(self.environment[b])

    def raycast(self, msg):
        rays = np.frombuffer(base64.b64decode(msg['rays']), dtype='<f4').reshape(-1, 3)
        result = np.full(len(rays), -1., dtype='<f4')
        nearest = float('inf')

        def hit(candidate):
            nonlocal nearest
            if candidate.collision in self.scannable:
                nearest = min(nearest, candidate.distance)
            return True

        for index, direction in enumerate(rays.tolist()):
            nearest = float('inf')
            self.query.raycast_all(msg['origin'], direction, msg['limit'], hit)
            if nearest != float('inf'):
                result[index] = nearest
        return {'distances': base64.b64encode(result).decode('ascii')}

    def camera_clearance(self, target, direction, distance):
        right = np.cross((0., 0., 1.), direction)
        right /= max(np.linalg.norm(right), 1e-8)
        up = np.cross(right, direction)
        nearest = distance

        def hit(candidate):
            nonlocal nearest
            if candidate.collision in self.architecture:
                nearest = min(nearest, max(.05, candidate.distance - .14))
            return True

        for offset in (np.zeros(3), .08*right, -.08*right, .08*up, -.08*up):
            self.query.raycast_all((target + offset).tolist(), direction.tolist(), distance + .14, hit)
        return nearest
