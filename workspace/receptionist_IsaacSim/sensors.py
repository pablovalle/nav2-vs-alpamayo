"""Filter PhysX ray hits and contact pairs against the scenario collision groups."""
import base64
from pathlib import Path
import sys

import numpy as np
# The SDK worker intentionally has no ROS Python path. Share this pure policy
# without importing the ROS environment or maintaining a second implementation.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/rcpt_common'))
from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
from omni.physx.bindings._physx import ContactEventType
from pxr import PhysicsSchemaTools


class Sensors:
    def __init__(self, stage, actors, *, robot_path='/World/G1', study=False, hall=False):
        self.query = get_physx_scene_query_interface()
        from pxr import Usd, UsdPhysics

        self.scannable = actors.scannable.copy()
        self.full_scannable = set()
        self.robot = set()
        self.robot_paths = set()
        self.robot_kind = 'go2' if robot_path.lower().endswith('go2') else 'g1'
        self.study = study
        self.parts = {}
        self.colliders = {}
        self.architecture = set()
        robot_prefix = robot_path + '/'
        for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            path = str(prim.GetPath())
            if not path.startswith(robot_prefix):
                self.full_scannable.add(path)
            if path.startswith(robot_prefix):
                self.robot_paths.add(path)
                identifier = PhysicsSchemaTools.sdfPathToInt(path)
                self.robot.add(identifier)
                self.parts[identifier] = path.removeprefix(robot_prefix)
            elif (prim.GetAttribute('receptionist:scan').Get() or
                  (hall and path.startswith(('/World/Collision/', '/World/Objects/')) and
                   'floor' not in path.lower())):
                self.architecture.add(path)
                self.scannable.setdefault(path, ('environment', prim.GetName()))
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
        full=bool(msg.get('full_sensors'))
        scannable=self.full_scannable if full else self.scannable
        from rcpt_common.sensor_occlusion import APERTURE_M,aperture_hit
        apertures=blocked=0
        for index,direction in enumerate(rays.tolist()):
            env=float('inf');own=float('inf');part=''
            def hit(candidate):
                nonlocal env,own,part
                if candidate.collision in scannable:env=min(env,candidate.distance)
                if full and candidate.collision in self.robot_paths and candidate.distance<own:
                    own=candidate.distance;part=candidate.collision
                return True
            self.query.raycast_all(msg['origin'],direction,msg['limit'],hit)
            if full and aperture_hit(self.robot_kind,part,own):
                own=float('inf')
                def body_hit(candidate):
                    nonlocal own
                    if candidate.collision in self.robot_paths:own=min(own,candidate.distance+APERTURE_M)
                    return True
                origin=(np.asarray(msg['origin'])+APERTURE_M*np.asarray(direction)).tolist()
                self.query.raycast_all(origin,direction,max(0.,msg['limit']-APERTURE_M),body_hit)
                apertures+=1
            if full and own<env:
                blocked+=1;continue
            if env!=float('inf'):result[index]=env
        return {'distances':base64.b64encode(result).decode('ascii'),
                'sensor_occlusion':dict(robot_blocked=blocked,aperture_requeries=apertures,optical_aperture_m=APERTURE_M)}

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
