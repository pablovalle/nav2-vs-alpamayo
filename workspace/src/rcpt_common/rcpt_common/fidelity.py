"""Centralized Low/High perception and localization fidelity configuration."""
import hashlib
import math
from pathlib import Path
import yaml

FIDELITY_LEVELS = ('legacy', 'low', 'high')
MODES = ('legacy', 'ground_truth', 'sensor_based')
BACKENDS = ('rko_slam', 'point_lio_amcl')
HIGH_BACKEND = {'g1': 'rko_slam', 'go2': 'point_lio_amcl'}
_LIDAR_FIELDS = {
    'noise_std_m', 'noise_per_m', 'dropout',
    'latency_s', 'latency_jitter_s', 'latency_distribution', 'bias_std_m',
}
_IMU_ERROR_FIELDS = {
    'gyro_std_rad_s', 'accel_std_mps2',
    'gyro_bias_std_rad_s', 'accel_bias_std_mps2',
    'latency_s', 'jitter_s',
}
_AMCL_FIELDS = {
    'min_particles', 'max_particles', 'max_beams',
    'laser_min_range', 'laser_max_range', 'laser_model_type',
    'sigma_hit', 'update_min_d', 'update_min_a', 'transform_tolerance',
    'alpha1', 'alpha2', 'alpha3', 'alpha4', 'alpha5',
}


def default_config_path() -> Path:
    source = Path(__file__).resolve().parents[2] / 'rcpt_bringup/config/fidelity.yaml'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('rcpt_bringup')) / 'config/fidelity.yaml'


def load_fidelity_config(path=None) -> tuple[dict, bytes, Path]:
    resolved = Path(path) if path else default_config_path()
    raw = resolved.read_bytes()
    config = yaml.safe_load(raw)
    if not isinstance(config, dict) or config.get('schema') != 2:
        raise ValueError(f'Unsupported fidelity configuration schema in {resolved}')
    return config, raw, resolved


def resolve_fidelity(fidelity='legacy', robot='g1', localization_mode=None):
    """Map public --fidelity (legacy|low|high) to (level, mode, backend).

    Accepts legacy localization_mode ('ground_truth'|'sensor_based') only if
    consistent with fidelity; rejects retired modes such as ground_truth_degraded.
    """
    if fidelity not in FIDELITY_LEVELS:
        raise ValueError('fidelity must be one of ' + ', '.join(FIDELITY_LEVELS))
    mode_from_arg = None
    if localization_mode not in (None, ''):
        if localization_mode not in MODES:
            raise ValueError('localization_mode must be one of ' + ', '.join(MODES))
        mode_from_arg = localization_mode

    if fidelity == 'legacy':
        if mode_from_arg in (None, 'legacy'):
            return 'legacy', 'legacy', None
        fidelity = 'low' if mode_from_arg == 'ground_truth' else 'high'
    elif mode_from_arg not in (None, 'legacy'):
        expected_mode = 'ground_truth' if fidelity == 'low' else 'sensor_based'
        if mode_from_arg != expected_mode:
            raise ValueError(
                f'Conflicting fidelity={fidelity!r} and localization_mode={mode_from_arg!r}'
            )

    if robot not in HIGH_BACKEND:
        raise ValueError(f'Explicit fidelity ({fidelity!r}) requires robot g1 or go2, got {robot!r}')
    if fidelity == 'low':
        return 'low', 'ground_truth', None
    return 'high', 'sensor_based', HIGH_BACKEND[robot]


def _validate_nonneg_finite(mapping, names, context):
    for key in names:
        value = mapping[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(f'Invalid {context} parameter: {key}')


class Fidelity:
    """Validated perception/localization fidelity configuration shared by both engines."""

    def __init__(self, path=None, level='low', seed=0, robot='go2'):
        if level in ('ground_truth', 'sensor_based'):
            level = 'low' if level == 'ground_truth' else 'high'
        if level not in ('low', 'high'):
            raise ValueError('Fidelity level must be low or high, got: ' + str(level))
        if robot not in HIGH_BACKEND:
            raise ValueError('Explicit fidelity requires robot g1 or go2, got: ' + str(robot))
        if type(seed) is not int or seed < 0:
            raise ValueError('sensor_seed must be a nonnegative integer')

        config, raw, resolved = load_fidelity_config(path)
        if robot not in config.get('robots', {}):
            raise ValueError('Fidelity configuration does not define robot ' + robot)

        self.config_path = resolved
        self.config = config
        self.seed = seed
        self.robot = robot
        self.level, self.mode, self.backend = resolve_fidelity(level, robot)
        level_spec = config['levels'][self.level]
        self.name = level_spec['profile']
        robot_cfg = config['robots'][robot]

        if self.level == 'high' and robot_cfg.get('high_backend') != self.backend:
            raise ValueError(f'Robot {robot} high_backend mismatch in {resolved}')

        self.lidar = dict(robot_cfg['lidar_profiles'][self.name])
        if set(self.lidar) != _LIDAR_FIELDS:
            raise ValueError('LiDAR profile has missing or unknown fields')
        _validate_nonneg_finite(self.lidar, _LIDAR_FIELDS - {'latency_distribution'}, 'LiDAR')
        if self.lidar['dropout'] >= 1.:
            raise ValueError('LiDAR dropout must be less than one')
        if self.lidar['latency_distribution'] not in ('normal', 'exponential'):
            raise ValueError('Invalid LiDAR latency distribution')
        if self.level == 'low' and any(v for k, v in self.lidar.items() if k != 'latency_distribution'):
            raise ValueError('Low fidelity (ground_truth) LiDAR profile must contain zero errors')

        self.sampling = dict(config['sampling'])
        for name in ('scan_period_s', 'imu_period_s'):
            value = self.sampling[name]
            if type(value) not in (int, float) or not math.isfinite(value) or not 0.01 <= value <= 1.0:
                raise ValueError(
                    name + ' must be in [0.01, 1.0] s: sensor sampling cannot exceed the 100 Hz state adapter'
                )

        self.imu = dict(config['imu'])
        imu_errors = dict(self.imu['errors'])
        if set(imu_errors) != _IMU_ERROR_FIELDS:
            raise ValueError('IMU error configuration has missing or unknown fields')
        _validate_nonneg_finite(imu_errors, _IMU_ERROR_FIELDS, 'IMU')
        self.imu['errors'] = imu_errors

        self.amcl = dict(config['amcl'])
        if set(self.amcl) != _AMCL_FIELDS:
            raise ValueError('AMCL configuration has missing or unknown fields')
        self.rko_lio = dict(config['rko_lio'])
        self.point_lio = dict(config['point_lio'])
        self.slam_toolbox = dict(config['slam_toolbox'])
        self.initial_prior = dict(config['initial_prior'])
        self.supervision = dict(config['supervision'])
        self.maps = dict(config.get('maps', {}))
        self.serialized_maps = dict(config.get('serialized_maps', {}))
        self.robot_config = dict(robot_cfg)

        provenance = dict(robot_cfg.get('provenance', {}))
        provenance.update(self.imu.get('provenance', {}))
        self.metadata = dict(
            fidelity_level=self.level,
            mode=self.mode,
            robot=self.robot,
            backend=self.backend,
            profile=self.name,
            seed=self.seed,
            declared_sensor=robot_cfg['declared_sensor'],
            locomotion_policy=robot_cfg['locomotion_policy'],
            config_sha256=hashlib.sha256(raw).hexdigest(),
            code_sha256={
                name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                for name in ('fidelity.py', 'sensor_errors.py', 'simulation_sensors.py', 'sensor_occlusion.py')
            },
            status=robot_cfg['status'],
            lidar=self.lidar,
            imu=self.imu,
            sampling=self.sampling,
            provenance=provenance,
            provenance_notes=config.get('provenance_notes', {}),
            sources=robot_cfg['sources'],
            truth_use=(
                'navigation pose/odometry and exact scan height/tilt projection; evaluation channel'
                if self.level == 'low'
                else 'evaluation only (sensor raycast/IMU generation and locomotion proprioception only)'
            ),
        )
