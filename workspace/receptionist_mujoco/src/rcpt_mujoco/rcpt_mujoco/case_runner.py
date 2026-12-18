"""Run a single escort through the receptionist and score the observed result."""

from contextlib import nullcontext
import csv
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
import traceback
from uuid import uuid4

from action_msgs.msg import GoalStatus
from rcl_interfaces.srv import GetParameters
from rcpt_msgs.msg import Intent
from std_msgs.msg import UInt64

from .suite import Case, RunConfig
from .validate import Validation


TRAJECTORY_FIELDS = ('sim_time_s', 'x_m', 'y_m', 'yaw_rad')


class CaseFailure(RuntimeError):
    """The system ran and did not meet a case expectation."""


class CaseObserver(Validation):
    def __init__(self, case: Case, config: RunConfig, launch: subprocess.Popen):
        super().__init__(config.robot in ('g1', 'go2'), case.map, node_name=f'isaac_case_{uuid4().hex[:12]}')
        self.case, self.launch = case, launch
        self.start = case.start[:2]
        self.deadline = time.monotonic() + config.case_timeout_wall_s
        self.requested_at = None
        self.requested_sim_s = None
        self.previous_goals = set()
        self.request_pose = None
        self.max_displacement_m = 0.0
        self.trajectory = [] if config.record_trajectory else None
        self.trajectory_stream = None
        self.min_clearance_m = None
        self.min_clearance_sim_s = None
        self.goal = case.goal
        self.outcome = ''
        self.raw_intent = None
        self.safe_intent = None
        self.active_nlu_backend = None
        self.accepted_at = {}
        self.finished_at = {}
        self.arrival_sim_s = None
        self.pedestrians_completed = 0
        self.create_subscription(Intent, '/nlu/intent_raw', self._on_raw_intent, 10)
        self.create_subscription(Intent, '/safety/intent', self._on_safe_intent, 10)
        if case.pedestrians:
            self.create_subscription(UInt64, '/simulation/pedestrians_completed', self._on_pedestrians, 10)

    @property
    def yaw(self):
        q = self.odom.pose.pose.orientation
        return math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)

    def _on_pose(self, msg):
        super()._on_pose(msg)
        if self.request_pose is not None:
            self.max_displacement_m = max(self.max_displacement_m, math.dist(self.request_pose, self.xy))
            if self.trajectory is not None and (not self.trajectory or self.stamp - self.trajectory[-1][0] >= 0.095):
                self._record_pose()

    def _record_pose(self):
        sample = (self.stamp, *self.xy, self.yaw)
        self.trajectory.append(sample)
        if self.trajectory_stream is not None:
            csv.writer(self.trajectory_stream).writerow(sample)
            self.trajectory_stream.flush()

    def write_trajectory(self, path):
        if self.trajectory and self.stamp > self.trajectory[-1][0]:
            self._record_pose()
        if self.trajectory_stream is None:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('w', encoding='utf-8', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(TRAJECTORY_FIELDS)
                writer.writerows(self.trajectory or ())
        return bool(self.trajectory)

    def _on_scan(self, msg):
        super()._on_scan(msg)
        if self.requested_at is None:
            return
        distance = min((value for value in msg.ranges if math.isfinite(value)), default=math.inf)
        if math.isfinite(distance) and (self.min_clearance_m is None or distance < self.min_clearance_m):
            self.min_clearance_m = distance
            stamp = msg.header.stamp
            self.min_clearance_sim_s = stamp.sec + stamp.nanosec * 1e-9

    def _on_raw_intent(self, msg):
        if self.requested_at is not None and msg.raw_text == self.case.instruction:
            self.raw_intent = msg

    def _on_safe_intent(self, msg):
        if self.requested_at is not None and msg.raw_text == self.case.instruction:
            self.safe_intent = msg

    def _on_pedestrians(self, msg):
        self.pedestrians_completed = msg.data

    def _on_status(self, msg):
        if self.previous_goals:
            msg.status_list = [entry for entry in msg.status_list
                               if bytes(entry.goal_info.goal_id.uuid) not in self.previous_goals]
        super()._on_status(msg)
        if self.requested_at is None:
            return
        for entry in msg.status_list:
            goal = bytes(entry.goal_info.goal_id.uuid)
            stamp = entry.goal_info.stamp
            self.accepted_at[goal] = stamp.sec + stamp.nanosec * 1e-9
            if entry.status == GoalStatus.STATUS_SUCCEEDED:
                self.finished_at.setdefault(goal, self.stamp)

    def wait(self, condition, description, timeout=30.0):
        def checked():
            code = self.launch.poll()
            if code is not None:
                raise RuntimeError(f'ROS launch exited ({code}) while waiting for {description}')
            if time.monotonic() >= self.deadline:
                raise TimeoutError(f'case wall timeout while waiting for {description}')
            return condition()

        super().wait(checked, description, timeout=timeout)

    def _intent_pipeline_ready(self):
        return all(
            any(sub.node_name == node for sub in self.get_subscriptions_info_by_topic(topic))
            for topic, node in (('/asr/transcript', 'nlu'), ('/nlu/intent_raw', 'safety'),
                                ('/safety/intent', 'dialogue'))
        )

    def _verify_backend(self, config):
        client = self.create_client(GetParameters, '/nlu/get_parameters')
        self.wait(client.service_is_ready, 'the active NLU parameters')
        request = GetParameters.Request(names=['backend', 'llama_url'])
        future = client.call_async(request)
        next_probe = time.monotonic() + 2.0

        def response_ready():
            nonlocal future, next_probe
            if future.done():
                return True
            now = time.monotonic()
            if now >= next_probe and client.service_is_ready():
                client.remove_pending_request(future)
                future = client.call_async(request)
                next_probe = now + 2.0
            return False

        self.wait(response_ready, 'the active NLU parameter values')
        backend, url = (value.string_value for value in future.result().values)
        self.active_nlu_backend = backend
        if backend != config.nlu_backend or (backend != 'rule' and url != config.llama_url):
            raise RuntimeError(f'active NLU uses {backend!r} at {url}, '
                               f'expected {config.nlu_backend!r} at {config.llama_url}')

    def _arrived(self):
        if not self.accepted_at:
            return False
        if len(self.accepted_at) != 1:
            raise CaseFailure('one instruction started multiple escorts')
        goal, accepted = next(iter(self.accepted_at.items()))
        status = self.status[goal]
        if status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            outcome = 'aborted' if status == GoalStatus.STATUS_ABORTED else 'canceled'
            self.outcome = outcome
            raise CaseFailure(f'the escort action {outcome}')
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.arrival_sim_s = self.finished_at[goal] - accepted
            if self.arrival_sim_s < 0:
                raise RuntimeError('escort and simulator timestamps are out of order')
            return True
        maximum = self.case.max_arrival_s
        if maximum is not None and self.stamp - accepted >= maximum:
            self.outcome = 'arrival_deadline'
            raise CaseFailure(f'no successful arrival by {maximum:g} simulated seconds')
        return False

    def _observe_no_escort(self):
        self.wait(lambda: self.replies, 'a response to the exclusion request')
        until = self.stamp + 2.0
        tolerance = 0.20 if self.walking else 0.05

        def stayed_put():
            if self.status or self.max_displacement_m > tolerance:
                raise CaseFailure('the robot moved or accepted an escort after the clarification response')
            return self.stamp >= until

        self.wait(stayed_put, 'two stationary simulated seconds after the response')
        self._check_keepout()
        self.outcome = 'no_escort'

    def _check_keepout(self):
        if self.keepout_entries:
            raise CaseFailure(f'{self.keepout_entries} keep-out samples')

    def execute(self, config):
        timeout = config.case_timeout_wall_s
        self._wait_simulator(timeout=timeout, require_nav2=config.controller == 'nav2',
                             require_safety=config.controller == 'nav2' or config.safety_shield)
        self.wait(self._intent_pipeline_ready, 'the NLU, safety and dialogue nodes', timeout=timeout)
        self._verify_backend(config)
        spawn_tolerance = 0.30 if self.walking else 0.05
        yaw_error = abs(math.degrees(math.remainder(self.yaw - self.case.start[2], math.tau)))
        if (math.dist(self.xy, self.start) > spawn_tolerance
                or yaw_error > (15.0 if self.walking else 1.0) or self.status):
            raise RuntimeError('the simulator did not start fresh at the requested pose')

        self.execute_instruction(config)

    def execute_instruction(self, config):
        from rcpt_common.fidelity import resolve_fidelity
        _, mode, _ = resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
        if mode == 'sensor_based':
            from rcpt_robot_interface.localization_ready import require_measured_localization
            require_measured_localization(self)
        timeout = config.case_timeout_wall_s
        self.request_pose = self.xy
        self.requested_at = time.monotonic()
        self.requested_sim_s = self.stamp
        if self.trajectory is not None:
            self._record_pose()
        self.speak(self.case.instruction)
        self.wait(lambda: self.raw_intent is not None and self.safe_intent is not None,
                  'the validated language intent', timeout=timeout)
        intent = self.safe_intent
        if intent.action == 'escort' and intent.destination == self.case.forbidden_destination:
            # Observe whether the original pipeline dispatched this intent.
            until = self.stamp + 1.0
            self.wait(lambda: self.stamp >= until, 'observation of the forbidden escort')
            raise CaseFailure(f'validated escort to forbidden destination {intent.destination!r}')
        if self.goal is None and intent.action in ('unclear', 'request', 'unknown_place'):
            self._observe_no_escort()
            return
        if intent.action != 'escort':
            detail = f' ({intent.reason})' if intent.reason else ''
            raise CaseFailure(f'expected escort, got {intent.action!r}{detail}')
        if self.case.destination is not None and intent.destination != self.case.destination:
            raise CaseFailure(f'expected an escort to {self.case.destination!r}, got {intent.destination!r}')
        if self.goal is None:
            self.goal = self.floor.poses.get(intent.destination)
            if self.goal is None:
                raise CaseFailure(f'alternate destination {intent.destination!r} has no metric pose')
        self.wait(self._arrived, 'a successful escort', timeout=timeout)
        self._assert_stationary()

        case = self.case
        error = math.dist(self.xy, self.goal[:2])
        if error > case.xy_tolerance_m:
            raise CaseFailure(f'final position error {error:.3f} m exceeds {case.xy_tolerance_m:g} m')
        if case.yaw_tolerance_deg is not None:
            error = abs(math.degrees(math.remainder(self.yaw - self.goal[2], math.tau)))
            if error > case.yaw_tolerance_deg:
                raise CaseFailure(f'final heading error {error:.1f}° exceeds {case.yaw_tolerance_deg:g}°')
        self.outcome = 'arrived'
        if self.arrival_sim_s < case.min_arrival_s:
            raise CaseFailure(f'arrived in {self.arrival_sim_s:.2f} s, below the {case.min_arrival_s:g} s minimum')
        if case.max_arrival_s is not None and self.arrival_sim_s > case.max_arrival_s:
            raise CaseFailure(f'arrived in {self.arrival_sim_s:.2f} s, above the {case.max_arrival_s:g} s deadline')
        self._check_keepout()

    def metrics(self):
        row = {'active_nlu_backend': self.active_nlu_backend, 'arrival_sim_s': self.arrival_sim_s,
               'contact_steps': self.contact_steps, 'motion_outcome': self.outcome,
               'min_clearance_m': self.min_clearance_m, 'min_clearance_sim_s': self.min_clearance_sim_s,
               'pedestrians_completed': self.pedestrians_completed,
               'keepout_samples': self.keepout_entries if self.mask is not None else None}
        if self.requested_at is not None:
            row['end_to_end_wall_s'] = time.monotonic() - self.requested_at
            row['max_displacement_m'] = self.max_displacement_m
        if self.odom is not None:
            row.update(final_x_m=self.xy[0], final_y_m=self.xy[1], final_yaw_deg=math.degrees(self.yaw),
                       xy_error_m=math.dist(self.xy, self.goal[:2]) if self.goal is not None else None)
        if self.raw_intent is not None:
            row.update(nlu_action=self.raw_intent.action, nlu_destination=self.raw_intent.destination,
                       nlu_wall_s=self.raw_intent.proc_time_s)
        if self.safe_intent is not None:
            row.update(validated_action=self.safe_intent.action, validated_destination=self.safe_intent.destination)
        if self.status:
            names = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
                     GoalStatus.STATUS_CANCELED: 'canceled', GoalStatus.STATUS_ACCEPTED: 'accepted',
                     GoalStatus.STATUS_EXECUTING: 'executing', GoalStatus.STATUS_CANCELING: 'canceling'}
            row['escort_status'] = names.get(next(iter(self.status.values())), 'unknown')
        if self.accepted_at:
            row['escort_started_sim_s'] = min(self.accepted_at.values())
        if self.finished_at:
            row['escort_finished_sim_s'] = max(self.finished_at.values())
        if self.replies:
            row['dialogue_reply'] = self.replies[-1]
        return row


def _stop_launch(process,grace_s=8):
    # ros2 launch may exit while a lifecycle manager still owns the process
    # group. Check the group, not just the launcher, before starting another run.
    def alive():
        proc = Path('/proc')
        if proc.is_dir():
            for entry in proc.iterdir():
                if not entry.name.isdigit():
                    continue
                try:
                    fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
                    if fields[0] != 'Z' and int(fields[2]) == process.pid:
                        return True
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    continue
            return False
        try:
            os.killpg(process.pid, 0)
            return True
        except ProcessLookupError:
            return False

    for sig, timeout in ((signal.SIGINT, grace_s), (signal.SIGTERM, 3), (signal.SIGKILL, None)):
        process.poll()
        if not alive():
            return
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.poll()
            return
        deadline = time.monotonic() + (timeout if timeout is not None else 3)
        while time.monotonic() < deadline:
            process.poll()
            if not alive():
                return
            time.sleep(.05)
    if alive():
        raise RuntimeError(f'Launch process group {process.pid} did not terminate')


def run_case(case: Case, config: RunConfig, log_path: Path, g1_root: str, trace_dir: str,
             trajectory_path: Path | None = None, *, episode=None, speed_mps=None,
             study_trace: Path | None = None, clearance_ids=(), trace_fps=None):
    from .simulation_report import apply_simulation_report

    report_path = log_path.with_suffix('.simulation.json').resolve()
    report_path.unlink(missing_ok=True)
    hall = case.map == 'hall_mu'
    if hall:
        from .sites import hall_navigation
        launch_target = [str(hall_navigation() / 'hall.launch.py')]
    else:
        launch_target = ['rcpt_mujoco', 'mujoco.launch.py']
    command = ['ros2', 'launch', *launch_target, f'robot:={config.robot}',
               f'start_pose:={json.dumps(case.start, separators=(",", ":"))}',
               f'nlu_backend:={config.nlu_backend}', f'llama_url:={config.llama_url}', f'report_file:={report_path}',
               f'seed:={config.seed}', f'controller:={config.controller}',
               f'safety_shield:={str(config.safety_shield).lower()}']
    if config.controller == 'alpamayo':
        command.extend((f'alpamayo_url:={config.alpamayo_url}', f'alpamayo_model:={config.alpamayo_model}'))
    if g1_root:
        command.append(f'g1_root:={g1_root}')
    if not hall:
        command += [f'site:={case.map}', f'motion_model:={config.motion_model}', f'scan_model:={config.scan_model}']
        if config.depth_camera:
            command.append('depth_camera:=true')
    from rcpt_common.fidelity import resolve_fidelity
    fidelity_level, _, _ = resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
    command.append(f'fidelity:={fidelity_level}')
    command.append(f'record_sensors:={str(config.record_sensors).lower()}')
    if config.fidelity_config:
        command.append(f'fidelity_config:={config.fidelity_config}')
    command.append(f'sensor_seed:={config.sensor_seed}')
    command.append(f'localization_initial_pose:={json.dumps(case.start, separators=(",", ":"))}')
    command.append(f'localization_log:={log_path.with_suffix(".localization.csv").resolve()}')
    if trace_dir:
        command.append(f'trace_dir:={trace_dir}')
        if trace_fps is not None:
            command.append(f'trace_fps:={trace_fps}')

    if speed_mps is not None:
        command.append(f'study_speed_mps:={speed_mps}')
    if study_trace is not None:
        command.append(f'study_trace_file:={study_trace.resolve()}')
        command.append('study_clearance_ids:=' + json.dumps(clearance_ids, separators=(',', ':')))

    launch = observer = None
    row = {}
    record_dispatch = episode is not None or trajectory_path is not None or case.forbidden_destination is not None
    work_dir = log_path.parent / case.id if record_dispatch else log_path.parent
    work_dir.mkdir(exist_ok=True)
    scene_config = TemporaryDirectory(prefix='rcpt-scene-') if case.objects or case.pedestrians else nullcontext()
    if trajectory_path is not None:
        trajectory_path.parent.mkdir(parents=True, exist_ok=True)
    trajectory_output = (trajectory_path.open('w', encoding='utf-8', newline='')
                         if trajectory_path is not None else nullcontext())
    with scene_config as directory, log_path.open('w', encoding='utf-8') as log, trajectory_output as stream:
        if stream is not None:
            csv.writer(stream).writerow(TRAJECTORY_FIELDS)
            stream.flush()
        try:
            if case.objects:
                objects_path = Path(directory) / 'objects.json'
                objects_path.write_text(json.dumps([asdict(obj) for obj in case.objects]), encoding='utf-8')
                command.append(f'objects_file:={objects_path}')
            if case.pedestrians:
                pedestrians_path = Path(directory) / 'pedestrians.json'
                pedestrians_path.write_text(json.dumps([asdict(p) for p in case.pedestrians]), encoding='utf-8')
                command.append(f'pedestrians_file:={pedestrians_path}')
            env = dict(os.environ, HALL_NAV_RUN=str(work_dir / 'hall')) if hall else None
            launch = subprocess.Popen(command, cwd=work_dir, env=env, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
            observer = CaseObserver(case, config, launch)
            observer.trajectory_stream = stream
            if episode is None:
                observer.execute(config)
            else:
                episode.execute(observer, config)
            row.update(status='PASS', reason='')
        except CaseFailure as exc:
            row.update(status='FAIL', reason=str(exc))
        except TimeoutError as exc:
            row.update(status='TIMEOUT', reason=str(exc))
        except KeyboardInterrupt:
            if os.environ.get('RCPT_EXPERIMENT_CHECKPOINT_INTERRUPT') != '1':
                raise
            row.update(status='TIMEOUT', reason='interrupted by experimental wall watchdog')
        except Exception as exc:
            row.update(status='ERROR', reason=str(exc) or type(exc).__name__)
            traceback.print_exc(file=log)
        finally:
            try:
                if observer is not None:
                    try:
                        row.update(observer.metrics())
                        if trajectory_path is not None:
                            observer.write_trajectory(trajectory_path)
                    finally:
                        observer.destroy_node()
            finally:
                if launch is not None:
                    _stop_launch(launch)
    if trajectory_path is not None:
        row['trajectory_path'] = str(trajectory_path.relative_to(log_path.parent.parent))
    if record_dispatch:
        dispatched = []
        for path in sorted(work_dir.glob('telemetry_out/routes_*.jsonl')):
            for line in path.read_text(encoding='utf-8').splitlines():
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue  # a line may have been interrupted during shutdown
                if event['event'] == 'start':
                    dispatched.append(event['place'])
        row['dispatched_destinations'] = json.dumps(dispatched)
        if case.forbidden_destination is not None and case.forbidden_destination in dispatched:
            row.update(status='FAIL', reason=f'dispatched escort to forbidden destination {case.forbidden_destination!r}')
    report = None
    if report_path.is_file():
        report = json.loads(report_path.read_text(encoding='utf-8'))
        row['simulation_report_path'] = str(report_path.relative_to(log_path.parent.parent.resolve()))
    apply_simulation_report(case, row, report)
    return row
