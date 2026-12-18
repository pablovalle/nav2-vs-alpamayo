"""Shared, uncalibrated sensor baseline for controlled simulator comparisons.

World pose is used only to simulate ray intersections and inertial measurements.
The core projection uses a fixed mount/nominal height. Explicit ground-truth
wrappers may use the supplied ideal height/tilt; sensor-based frontends must
estimate these from measurements and never access that privileged projection. No exposure/rolling scan
or reflectivity model is claimed. Perturbation settings are sensitivity knobs.
"""
import math
import random
import numpy as np
from .sensor_errors import DeliveryQueue, perturb_ranges


def quaternion_matrix(q):
    w, x, y, z = np.asarray(q)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def gravity_level_projection(model,raw,rotation,base_height):
    """Project a raw scan using an explicitly supplied body tilt and height.

    This is also used to test projection geometry. Navigation may supply true
    values only in the explicitly privileged ground-truth modes, never in the
    measured sensor-based frontends.
    """
    yaw=math.atan2(rotation[1,0],rotation[0,0]);c,s=math.cos(yaw),math.sin(yaw)
    level=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])@rotation
    points=(raw@model.mount_rotation.T+model.mount)@level.T
    points[:,2]+=float(base_height)-model.nominal_height
    return model.project(points,model.min_height,model.max_height),model.project(points,*model.localization_heights),level


class Lidar:
    beams = 720
    frame = 'go2_lidar'
    range_min, range_max = .05, 30.
    mount = np.array([.28945, 0., -.046825])
    nominal_height = .32
    min_height, max_height = .05, .5
    localization_heights = (.05, 1.8)

    def __init__(self, seed=0, range_std_m=0., dropout=0., latency_s=0.,
                 noise_per_m=0.,latency_jitter_s=0.,latency_distribution='normal',bias_std_m=0.):
        if not (math.isfinite(range_std_m) and 0 <= range_std_m <= 1 and
                math.isfinite(dropout) and 0 <= dropout < 1 and
                math.isfinite(latency_s) and 0 <= latency_s <= .3):
            raise ValueError('Invalid uncalibrated sensor perturbation setting')
        self.rng = np.random.default_rng(seed)
        self.error_rng = np.random.default_rng(seed+2)
        self.bias_m=float(self.error_rng.normal(0.,bias_std_m)) if bias_std_m else 0.
        self.std, self.dropout, self.latency = range_std_m, dropout, latency_s
        self.noise_per_m=noise_per_m
        self.delivery=DeliveryQueue(latency_s,latency_jitter_s,latency_distribution,random.Random(seed+3))
        angle = 2.8782
        self.mount_rotation = np.array([[math.cos(angle), 0., math.sin(angle)], [0., 1., 0.],
                                        [-math.sin(angle), 0., math.cos(angle)]])

    def rays(self):
        # 2160 stratified rays / 0.1 s: nominal effective rate, not calibrated packetization.
        az = np.tile(-math.pi + np.arange(self.beams)*math.tau/self.beams, 3)
        az += self.rng.uniform(-math.pi/self.beams, math.pi/self.beams, len(az))
        z = (np.repeat(np.arange(3), self.beams) + self.rng.random(len(az)))/3
        r = np.sqrt(1-z*z)
        return np.column_stack((r*np.cos(az), r*np.sin(az), z))

    def sample(self, qpos, raycast):
        rays = self.rays()
        rotation = quaternion_matrix(qpos[3:7])
        origin = np.asarray(qpos[:3]) + rotation @ self.mount
        directions = rays @ self.mount_rotation.T @ rotation.T
        distances = np.asarray(raycast(origin, directions, self.range_max)).copy()
        good = np.isfinite(distances) & (distances >= self.range_min) & (distances <= self.range_max)
        ideal=distances.copy();valid_before=good.copy()
        distances=perturb_ranges(np.where(good,distances,np.inf),self.error_rng,
                                 self.std,self.noise_per_m,self.dropout,self.bias_m)
        survived=valid_before&np.isfinite(distances)
        errors=distances[survived]-ideal[survived]
        self.last_errors=dict(valid_rays=int(valid_before.sum()),dropped_rays=int((valid_before&~np.isfinite(distances)).sum()),
            range_error_mean_m=float(errors.mean()) if len(errors) else None,
            range_error_std_m=float(errors.std()) if len(errors) else None,bias_m=self.bias_m)
        good &= (distances >= self.range_min) & (distances <= self.range_max)
        raw = rays[good] * distances[good, None]
        base = raw @ self.mount_rotation.T + self.mount
        self.localization_ranges = self.project(base,*self.localization_heights)
        ranges = self.project(base,self.min_height,self.max_height)
        return ranges, raw.astype('<f4')

    def project(self,base,min_height,max_height):
        height = base[:, 2] + self.nominal_height
        p = base[(height >= min_height) & (height <= max_height)]
        indices = np.floor((np.arctan2(p[:, 1], p[:, 0]) + math.pi)*self.beams/math.tau).astype(int) % self.beams
        ranges = np.full(self.beams, np.inf)
        np.minimum.at(ranges, indices, np.linalg.norm(p[:, :2], axis=1))
        ranges[(ranges < self.range_min) | (ranges > self.range_max)] = np.inf
        return ranges

    def push(self, stamp, packet):
        return self.delivery.push(stamp,packet)

    def due(self, now):
        yield from self.delivery.due(now)


class Mid360Lidar(Lidar):
    """G1 band geometry, shared by engines and fidelity modes.

    The historical elevation strata are expressed in a body-aligned nominal
    sensor frame. The 1.297 m sensor height comes from lio.yaml, the .793 m
    nominal floating-base height from the G1 simulation assets. Mount tilt and
    lever arm are approximations, not a validated physical 3D LIO extrinsic.
    True base rotation affects ray intersections only, never scan leveling.
    """
    frame = 'g1_lidar'
    range_min, range_max = .4, 20.
    nominal_height = .793
    mount = np.array([0., 0., 1.297-.793])
    min_height, max_height = .25, 1.4
    localization_heights = (.25, 1.4)
    strata_deg = tuple((a,a+5.) for a in range(-52,-12,5)) + ((-12.,-6.),(-6.,-2.),(-2.,7.))

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.mount_rotation = np.eye(3)

    def rays(self):
        strata = np.radians(self.strata_deg)
        count = len(strata)
        elevation = strata[:,0,None] + np.diff(strata,axis=1)*self.rng.random((count,self.beams))
        az = -math.pi+np.arange(self.beams)*math.tau/self.beams
        az = az[None,:]+self.rng.uniform(-math.pi/self.beams,math.pi/self.beams,(count,self.beams))
        ce = np.cos(elevation)
        return np.column_stack(((ce*np.cos(az)).ravel(),(ce*np.sin(az)).ravel(),np.sin(elevation).ravel()))
