"""Connect the study to a simulator's existing JSON cases and ROS runner."""

from contextlib import contextmanager
from dataclasses import replace
from importlib import import_module
import os
import random
import shutil
from pathlib import Path

from rcpt_common.floor_map import load_floor_map

from .episode import Episode
from .trace import read_trace


class RosSimulator:
    def __init__(self, name, config_file, g1_root=None, domain_id=None, *,
                 fidelity=None, fidelity_config='', sensor_seed=None):
        package = {'mujoco': 'rcpt_mujoco', 'isaac': 'rcpt_isaacsim'}[name]
        self.name = name
        self.suite = import_module(package + '.suite')
        self.sites = import_module(package + '.sites')
        self.runner = import_module(package + '.case_runner')
        self.suite_runner = import_module(package + '.suite_runner')
        overrides = {'record_trajectory': False, 'video': 'all'}
        if fidelity is not None:
            overrides['fidelity'] = fidelity
            overrides['localization_mode'] = 'legacy'
        if fidelity_config:
            overrides['fidelity_config'] = fidelity_config
        if sensor_seed is not None:
            if sensor_seed < 0:
                raise ValueError('--sensor-seed must be a nonnegative integer')
            overrides['sensor_seed'] = sensor_seed
        self.config = replace(self.suite.load_config(config_file), **overrides)
        from rcpt_common.fidelity import resolve_fidelity
        resolve_fidelity(self.config.fidelity, self.config.robot, localization_mode=self.config.localization_mode)
        self.g1_root = g1_root
        if name == 'mujoco' and (self.config.robot == 'g1') != (g1_root is not None):
            raise ValueError('MuJoCo requires --g1-root exactly when the harness config selects robot "g1"')
        self.domain_id = random.randrange(60, 101) if domain_id is None else domain_id

    def map(self, name):
        site = self.sites.load_site(name)
        return site, load_floor_map(site.places)

    def resolve(self, path):
        return self.suite.load_suite(path, lambda name: self.map(name)[1])

    @contextmanager
    def session(self):
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        if not shutil.which('ffmpeg'):
            raise RuntimeError('FFmpeg is required to record the videos')
        if self.name == 'mujoco':
            self.suite_runner._preflight(self.config, self.g1_root)
        else:
            self.suite_runner._preflight(replace(self.config, video='off'))
            engine = os.environ.get('RCPT_ISAAC_PYTHON')
            if not engine or not os.access(engine, os.X_OK):
                raise ValueError('RCPT_ISAAC_PYTHON must point to the Isaac Sim Python executable')
            os.environ.setdefault('RCPT_ISAAC_HEADLESS', '1')

        os.environ['ROS_DOMAIN_ID'] = str(self.domain_id)
        if 'NetworkInterface' not in os.environ.get('CYCLONEDDS_URI', ''):
            os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            yield
        finally:
            rclpy.try_shutdown()

    def run(self, case, return_case, directory, speed_mps, clearance_ids):
        log_dir = directory / 'logs'
        log_dir.mkdir()
        log = log_dir / 'runner.log'
        trace = directory / 'telemetry.jsonl'
        episode = Episode(return_case)
        options = {
            'episode': episode, 'speed_mps': speed_mps, 'study_trace': trace,
            'clearance_ids': clearance_ids,
        }
        if self.name == 'mujoco':
            replay = directory / 'replay'
            row = self.runner.run_case(case, self.config, log, str(self.g1_root or ''), str(replay), **options)
        else:
            row = self.runner.run_case(case, self.config, log, video_path=directory / 'video.mp4', **options)
        return row, episode.legs, read_trace(trace) if trace.is_file() else []

    def finish_video(self, case, directory):
        video = directory / 'video.mp4'
        if self.name == 'mujoco':
            replay = directory / 'replay'
            avatar_root = Path(os.environ.get(self.suite_runner.AVATAR_ROOT_ENV, self.config.avatar_root))
            print(f'{case.id}: preparando vídeo de MuJoCo…', flush=True)
            result = self.suite_runner._video(replay, directory, 'runner', avatar_root.expanduser().resolve(),
                                              output=video, show_progress=True)
            if 'video_path' in result:
                shutil.rmtree(replay, ignore_errors=True)
            return result
        if video.is_file() and video.stat().st_size > 0:
            return {'video_path': video.name}
        return {'video_error': f'Isaac Sim did not write the video (see logs/{case.id}/isaac.log)'}
