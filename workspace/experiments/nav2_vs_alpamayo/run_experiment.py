"""Run checkpointed MuJoCo and Isaac Sim navigation experiments one repetition at a time."""

import argparse
from collections import Counter, defaultdict, deque
from concurrent.futures import CancelledError, FIRST_COMPLETED, ThreadPoolExecutor, wait
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlsplit
from urllib.request import urlopen

import yaml

from experiments.nondeterminism_pilot.analyze_pilot import yes
from experiments.nondeterminism_pilot.run_pilot import (
    PREFLIGHT, SIMULATORS, _atomic_json, _digest, _rows, _run_worker, _stop_descendants, _write_row, lock, runtime_for,
)
from .build_suites import APPROACHES, ENVIRONMENTS, HERE, REPO, ROBOT_RADII, SCENARIOS, SUITES, shared_hall_map
from .trajectory_metrics import FIELDS as TRAJECTORY_METRICS
from .trajectory_metrics import TRAJECTORY_FIELDS, compute

OUTPUT = HERE / "output_runs"
MODEL = "nvidia/Alpamayo2-Edge-Robotics"
KEY_FIELDS = ("simulator", "robot", "approach", "environment", "case_id", "rep")
FIELDS = (
    "stage", "simulator", "robot", "approach", "environment", "scenario_id", "case_id", "rep",
    "status", "motion_outcome", "arrival_sim_s", "end_to_end_wall_s", "xy_error_m", "final_x_m",
    "final_y_m", "final_yaw_deg", "estimated_route_m", "path_length_m", "spl", "progress_ratio",
    "mean_speed_mps", "contact_steps", "contact_violation", "first_contact_sim_s", "first_contact_entity",
    "first_contact_type", "contacts_by_entity", "keepout_samples", "min_clearance_m", "min_clearance_sim_s",
    "min_object_dist_m", "closest_object_id", "min_object_dist_sim_s", "near_miss_steps",
    "rms_linear_acc_mps2", "rms_planar_jerk_mps3", "p95_planar_jerk_mps3", "max_planar_jerk_mps3",
    "rms_angular_vel_rps", "rms_angular_acc_rps2", "heading_oscillation_rad", "stuck_time_s", "stuck_ratio",
    "reason", "trajectory_path", "video_path", "log_path", "video_error", "ros_domain_id",
)
DOMAINS = tuple(range(10, 102))
DOMAIN_LOCKS = Path(tempfile.gettempdir()) / f"rcpt-isaac-dds-{os.getuid()}"


@dataclass(frozen=True)
class Configuration:
    simulator: str
    robot: str
    approach: str
    case: dict
    index: int

    @property
    def key(self):
        return self.simulator, self.robot, self.approach, self.case["environment"], self.case["id"]

    def artifact(self, root, kind, rep, ext):
        return root.joinpath(kind, *self.key[:-1], f"{self.key[-1]}_rep{rep:02d}.{ext}")

    def domain(self, rep, capacity):
        return DOMAINS[(self.index * capacity + rep - 1) % len(DOMAINS)]


def configurations(manifest, args):
    scenarios = set(getattr(args, "scenarios", SCENARIOS))
    case_ids = set(getattr(args, "case_ids", ()))
    index = 0
    for simulator in SIMULATORS:
        for robot in ROBOT_RADII:
            for approach in APPROACHES:
                for case in manifest["cases"]:
                    if (simulator in args.simulators and robot in args.robots and approach in args.approaches
                            and case["environment"] in args.envs and case["scenario_id"] in scenarios
                            and (not case_ids or case["id"] in case_ids)):
                        yield Configuration(simulator, robot, approach, case, index)
                    index += 1



def _format_duration(seconds):
    seconds = max(0, int(round(seconds)))
    hours, rem = divmod(seconds, 3600)
    minutes, secs = divmod(rem, 60)
    return f"{hours:d}:{minutes:02d}:{secs:02d}" if hours else f"{minutes:02d}:{secs:02d}"


class RunProgress:
    def __init__(self, stage, plan, args, rows):
        self.stage = stage
        self.stream = sys.stderr
        self.tty = self.stream.isatty()
        self.drawn = False
        self.reps = args.reps
        self.capacity = args.adaptive_max_reps or args.reps
        self.total_capacity = len(plan) * self.capacity
        self.saved = {}
        self.skipped = {}
        self.resumed = 0
        self.completed = 0
        self.activity = "preparando ejecuciones"
        self.active = set()
        self.started = time.monotonic()
        self.done = threading.Event()
        self.lock = threading.Lock()
        for config in plan:
            self.sync(config, rows)
        self.thread = threading.Thread(target=self._refresh, daemon=True)

    def sync(self, config, rows, *, resumed=True):
        base = [rows.get((*config.key, str(rep))) for rep in range(1, self.reps + 1)]
        extra = sum((*config.key, str(rep)) in rows for rep in range(self.reps + 1, self.capacity + 1))
        saved = sum(row is not None for row in base) + extra
        skipped = (self.capacity - self.reps - extra if self.capacity > self.reps and all(base)
                   and len({_verdict(row) for row in base}) == 1 else 0)
        with self.lock:
            if resumed:
                self.resumed += saved - self.saved.get(config.key, 0)
            else:
                self.completed += saved - self.saved.get(config.key, 0)
            self.saved[config.key] = saved
            self.skipped[config.key] = skipped

    def _render(self, *, end=False):
        with self.lock:
            finished = self.resumed + self.completed
            total = self.total_capacity - sum(self.skipped.values())
            remaining = max(0, total - finished)
            filled = 20 * finished // total if total else 20
            percent = 100 * finished / total if total else 100.0
            elapsed_s = max(0.0, time.monotonic() - self.started)
            clock = _format_duration(elapsed_s)
            if remaining == 0:
                eta = "00:00"
            elif self.completed > 0 and elapsed_s > 0:
                eta = _format_duration(elapsed_s * remaining / self.completed)
            else:
                eta = "--:--"
            line = (f"[{self.stage}] [{'#' * filled}{'-' * (20 - filled)}] {finished}/{total} "
                    f"({percent:.1f}%) · {self.resumed} recuperadas · {clock} · ETA {eta} · {len(self.active)} activas")
            if self.tty:
                width = max(1, shutil.get_terminal_size((120, 24)).columns - 1)
                move = "\r\x1b[1A" if self.drawn else ""
                line = f"{move}\r\x1b[2K{line[:width]}\n\r\x1b[2K{self.activity[:width]}"
                self.drawn = True
            else:
                line += f" · {self.activity}"
            print(line, end="\n" if end or not self.tty else "", file=self.stream, flush=True)

    def _refresh(self):
        while not self.done.wait(1 if self.tty else 30):
            self._render()

    def update(self, activity, *, config=None, running=True):
        with self.lock:
            self.activity = activity
            if config is not None:
                if running:
                    self.active.add(config.key)
                else:
                    self.active.discard(config.key)
        self._render()

    def __enter__(self):
        self._render()
        self.thread.start()
        return self

    def __exit__(self, error, *_):
        self.done.set()
        self.thread.join()
        with self.lock:
            self.activity = "finalizado" if error is None else f"interrumpido ({error.__name__})"
        self._render(end=True)

def _legacy_csv(path):
    if not path.is_file():
        return False
    with path.open(newline="", encoding="utf-8") as stream:
        return tuple(next(csv.reader(stream), ())) == tuple(field for field in FIELDS if field != "simulator")


def read_rows(path, recover=False):
    if _legacy_csv(path):
        old = _rows(path, recover, fields=tuple(field for field in FIELDS if field != "simulator"),
                    key_fields=KEY_FIELDS[1:])
        return {("isaacsim", *key): dict(row, simulator="isaacsim") for key, row in old.items()}
    return _rows(path, recover, fields=FIELDS, key_fields=KEY_FIELDS)


def _upgrade_csv(path):
    if _legacy_csv(path):
        rows = read_rows(path, recover=True)
        with tempfile.NamedTemporaryFile(mode="w", newline="", encoding="utf-8", dir=path.parent,
                                         delete=False) as stream:
            writer = csv.DictWriter(stream, FIELDS)
            writer.writeheader()
            writer.writerows(rows.values())
            stream.flush()
            os.fsync(stream.fileno())
        Path(stream.name).replace(path)


def _verdict(row):
    contact = row.get("contact_violation")
    return row["status"], yes(contact) if contact not in (None, "") else None


def scheduled(config, rows, reps, maximum):
    """Yield the missing repetitions, or the conditional tail once the base is observed."""
    base = [rows.get((*config.key, str(rep))) for rep in range(1, reps + 1)]
    missing = [rep for rep, row in enumerate(base, 1) if row is None]
    if missing:
        return missing
    if maximum and len({_verdict(row) for row in base}) > 1:
        return [rep for rep in range(reps + 1, maximum + 1) if (*config.key, str(rep)) not in rows]
    return []


def _health(url, model):
    endpoint = url.rstrip("/") + "/health"
    try:
        with urlopen(endpoint, timeout=5) as response:
            health = json.load(response)
        if health.get("status") != "ok" or health.get("model", model) != model:
            raise ValueError(f"server reported {health!r}")
    except (OSError, ValueError, AttributeError) as exc:
        raise RuntimeError(f"Alpamayo health check failed at {endpoint}: {exc}") from exc


def _prepare(args, manifest, root):
    root.mkdir(parents=True, exist_ok=True)
    env = {"RCPT_MAINFLOOR_PLACES": str(args.suites_dir / manifest["mainfloor_places"])}
    hall = manifest["hall_overrides"]
    hall_env = {
        "RCPT_HALL_PLACES": str(args.suites_dir / hall["places"]),
        "RCPT_HALL_SITE_PARAMS": str(args.suites_dir / hall["site_params"]),
    }
    hall_files = {file.name: file.read_text(encoding="utf-8") for file in
                  [Path(value) for value in hall_env.values()]}
    places = Path(hall_env["RCPT_HALL_PLACES"])
    catalog = places.with_name(yaml.safe_load(hall_files[places.name])["destinations_file"])
    hall_files[catalog.name] = catalog.read_text(encoding="utf-8")
    suites = {name: args.suites_dir / file for name, file in manifest["suites"].items()}
    options = dict(reps=args.reps, adaptive_max_reps=args.adaptive_max_reps, video_mode=args.video_mode,
                   timeout_s=args.timeout_s, alpamayo_url=args.alpamayo_url, alpamayo_model=args.alpamayo_model,
                   g1_camera_preset=(os.environ.get("RCPT_G1_CAMERA_PRESET", "normal").strip().lower() or "normal"),
                   alpamayo_prompt_mode=(os.environ.get("RCPT_ALPAMAYO_PROMPT_MODE", "static_vln").strip().lower()
                                         or "static_vln"))
    if getattr(args, "sensor_seed", None) is not None:
        options["sensor_seed"] = args.sensor_seed
    protocol = dict(options, manifest_hash=_digest(manifest), hall_hash=_digest(hall_files),
                    mainfloor_places_hash=_digest(Path(env["RCPT_MAINFLOOR_PLACES"]).read_text()),
                    suite_hashes={name: _digest(json.loads(path.read_text())) for name, path in suites.items()})
    fidelity = getattr(args, "fidelity", "legacy")
    fidelity_config = getattr(args, "fidelity_config", "")
    record_sensors = bool(getattr(args, "record_sensors", False))
    fidelity_contract = {"fidelity": fidelity, "fidelity_config": fidelity_config}
    contract_path = root / "fidelity.json"
    if contract_path.is_file() and json.loads(contract_path.read_text()) != fidelity_contract:
        raise ValueError("Output root already belongs to a different fidelity configuration")
    if not args.dry_run and (fidelity != "legacy" or contract_path.is_file()):
        root.mkdir(parents=True, exist_ok=True)
        _atomic_json(contract_path, fidelity_contract)
    config_dir = root / ".configs"
    with lock(root / ".checkpoint.lock"):
        protocol_path = root / "protocol.json"
        previous = json.loads(protocol_path.read_text()) if protocol_path.exists() else {}
        mujoco_root = previous.pop("mujoco_g1_root", None)
        if previous:
            # Protocol files written before camera/prompt fingerprinting recorded neither key.
            previous.setdefault("g1_camera_preset", "normal")
            previous.setdefault("alpamayo_prompt_mode", "static_vln")
        if previous and previous != protocol:
            upgradable = (
                previous.get("video_mode") == "first"
                and protocol.get("video_mode") == "outcome"
                and {k: v for k, v in previous.items() if k != "video_mode"}
                == {k: v for k, v in protocol.items() if k != "video_mode"}
            )
            if not upgradable:
                raise ValueError(f"{root} was prepared with a different protocol; choose a different --output-dir")
        if "mujoco" in args.simulators and "g1" in args.robots:
            if mujoco_root and mujoco_root != str(args.g1_root):
                raise ValueError(f"{root} uses a different MuJoCo G1 model root")
            mujoco_root = str(args.g1_root)
        if mujoco_root:
            protocol["mujoco_g1_root"] = mujoco_root
        if not args.dry_run and not args.resume and read_rows(root / "runs.csv", recover=True):
            raise ValueError("--no-resume requires a stage with no recorded runs")
        if not args.dry_run:
            _upgrade_csv(root / "runs.csv")
            _atomic_json(protocol_path, protocol)
            _atomic_json(root / "manifest.json", manifest)
            planned_path = root / "requested_simulators.json"
            planned = set(json.loads(planned_path.read_text())) if planned_path.is_file() else set()
            _atomic_json(planned_path, sorted(planned | set(args.simulators)))
            configurations_path = root / "requested_configurations.json"
            requested = set(map(tuple, json.loads(configurations_path.read_text()))) if configurations_path.is_file() else set()
            requested.update((*config.key[:-1], config.case["scenario_id"], config.case["id"])
                             for config in configurations(manifest, args))
            _atomic_json(configurations_path, sorted(requested))
        for robot in args.robots:
            for approach in args.approaches:
                controller, shield = APPROACHES[approach]
                fidelity_fields = (
                    {
                        "fidelity": fidelity,
                        **({"fidelity_config": fidelity_config} if fidelity_config else {}),
                        **({"record_sensors": True} if record_sensors else {}),
                    }
                    if fidelity != "legacy"
                    else {}
                )
                _atomic_json(config_dir / f"{robot}_{approach}.json", {
                    "robot": robot, "controller": controller, "safety_shield": shield,
                    **fidelity_fields,
                    "alpamayo_url": args.alpamayo_url, "alpamayo_model": args.alpamayo_model,
                    "nlu_backend": "rule", "video": "off", "record_trajectory": True, "depth_camera": False,
                    "case_timeout_wall_s": args.timeout_s,
                })
    return {**env, **hall_env}, suites


def _simulator_env(simulator):
    if simulator == "mujoco":
        return {"MUJOCO_GL": "egl", "RCPT_HALL_ROOT": str(REPO / "environments/hall_mu")}
    return {"RCPT_ISAAC_LIGHT": "1", "RCPT_ISAAC_RENDERER": "RaytracedLighting", "RCPT_ISAAC_CAPTURE": "0"}


def _outcome_bucket(status):
    return "pass" if status == "PASS" else "fail"


def recorded_video_buckets(config, rows):
    """Return {'pass', 'fail'} outcome buckets that already have a finalized video for config."""
    buckets = set()
    prefix = config.key
    for key, row in rows.items():
        if key[:-1] == prefix and row.get("video_path"):
            buckets.add(_outcome_bucket(row.get("status", "")))
    return buckets


def _should_record_video(video_mode, rep, recorded_buckets):
    if video_mode == "none":
        return False
    if video_mode == "first":
        return rep == 1
    if video_mode == "outcome":
        return recorded_buckets != {"pass", "fail"}
    raise ValueError(f"unsupported video_mode: {video_mode!r}")


def command_for(config, rep, root, runtime, env, suite, args, *, record_video=None):
    work = root.joinpath(".work", *config.key, f"rep{rep:02d}")
    if record_video is None:
        record_video = _should_record_video(args.video_mode, rep, set())
    video = config.artifact(root, "videos", rep, "mp4") if record_video else None
    token = _digest(str(work))
    domain = config.domain(rep, args.adaptive_max_reps or args.reps)
    extra = []
    if config.simulator == "mujoco":
        if config.robot == "g1":
            extra.extend(("--g1-root", args.g1_root))
        if video:
            extra.extend(("--trace-dir", work / "trace", "--trace-fps", 20))
    elif video:
        extra.extend(("--video-path", video))
    if getattr(args, "fidelity", "legacy") != "legacy" or getattr(args, "sensor_seed", None) is not None:
        base_seed = getattr(args, "sensor_seed", None)
        extra.extend(("--sensor-seed", (base_seed if base_seed is not None else 0) + rep - 1))
    command = runtime.command({
        **env, **_simulator_env(config.simulator), "RCPT_PILOT_RUN_TOKEN": token,
        "ROS_LOG_DIR": str(work / "ros"), "ROS_DOMAIN_ID": str(domain),
        "RCPT_EXPERIMENT_CHECKPOINT_INTERRUPT": "1", "RCPT_STAGE_DIR": str(work / "engine"),
    }, "-m", f"rcpt_{config.simulator}.suite_runner", suite, "--case-id", config.case["id"],
        "--config", root / ".configs" / f"{config.robot}_{config.approach}.json",
        "--output-dir", work / "native", "--ros-domain-id", domain, *extra)
    return command, work, video, token, domain


def replay_command(runtime, work, video):
    return runtime.command({"MUJOCO_GL": "egl", "RCPT_PILOT_RUN_TOKEN": _digest(str(work / "trace"))},
                           "-m", "rcpt_mujoco.video", work / "trace", video,
                           "--camera", "rear", "--resolution", 960, 540)


def _render_mujoco(runtime, work, video, timeout, stop=None):
    token = _digest(str(work / "trace"))
    _stop_descendants(token)
    if video.is_file() and video.stat().st_size:
        return True, ""
    trace = work / "trace" / "state.jsonl"
    if not trace.is_file() or not trace.stat().st_size:
        return False, "no simulator state was recorded"
    partial = video.with_suffix(".part.mp4")
    try:
        timed_out, code = _run_worker(replay_command(runtime, work, video), work / "video.log", token,
                                     timeout, grace=5, stop=stop)
    except OSError as exc:
        return False, f"could not start MuJoCo replay: {exc}"
    finally:
        partial.unlink(missing_ok=True)
    if timed_out:
        return False, f"MuJoCo replay exceeded {timeout:g} wall seconds"
    if code or not video.is_file() or not video.stat().st_size:
        return False, f"MuJoCo replay failed (exit {code}; see run log)"
    return True, ""


def _native_result(work, case_id):
    for path in sorted(work.glob("native/*/results.csv"), reverse=True):
        with path.open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                if None not in row.values() and row.get("case_id") == case_id and row.get("status") in {
                    "PASS", "FAIL", "TIMEOUT", "ERROR",
                }:
                    return row
    return {}


def _artifact_source(work, kind, case_id, ext):
    return next(iter(sorted(work.glob(f"native/*/{kind}/{case_id}.{ext}"), reverse=True)), None)


def measure_trajectory(path, case, robot, row):
    poses = [tuple(case[key][axis] for axis in ("x_m", "y_m")) for key in ("start_pose", "goal_pose")]
    return compute(path, start=poses[0], goal=poses[1], estimated_route_m=case["estimated_route_m"],
                   succeeded=row.get("motion_outcome") == "arrived" or row.get("status") == "PASS",
                   robot_radius_m=ROBOT_RADII[robot], objects=case["objects"])


def execute(config, rep, root, runtime, env, suite, args, progress=None, stop=None, recorded_buckets=None):
    seen_buckets = set() if recorded_buckets is None else set(recorded_buckets)
    want_capture = _should_record_video(args.video_mode, rep, seen_buckets)
    command, work, video, token, domain = command_for(
        config, rep, root, runtime, env, suite, args, record_video=want_capture
    )
    work.mkdir(parents=True, exist_ok=True)
    case_id = config.case["id"]
    runner_log = work / "runner.log"
    outcome_path = work / "watchdog.json"
    with lock(DOMAIN_LOCKS / f"{domain}.lock", stop=stop):
        owner = DOMAIN_LOCKS / f"{domain}.json"
        if owner.is_file():
            _stop_descendants(json.loads(owner.read_text())["token"])
            owner.unlink()
        _stop_descendants(token)
        max_error_retries = 3
        for attempt in range(max_error_retries + 1):
            native = _native_result(work, case_id)
            if not native and not outcome_path.exists():
                if stop is not None and stop.is_set():
                    raise CancelledError()
                if config.approach != "nav2":
                    _health(args.alpamayo_url, args.alpamayo_model)
                if video:
                    video.unlink(missing_ok=True)
                # A partial attempt has no checkpoint. Remove its native artifacts
                # before retrying so a new startup failure cannot inherit old metrics.
                shutil.rmtree(work / "native", ignore_errors=True)
                shutil.rmtree(work / "engine", ignore_errors=True)
                shutil.rmtree(work / "trace", ignore_errors=True)
                shutil.rmtree(work / "ros", ignore_errors=True)
                _atomic_json(owner, {"token": token})
                try:
                    timed_out, returncode = _run_worker(command, runner_log, token, args.timeout_s,
                                                        grace=55 if video and config.simulator == "isaacsim" else 15,
                                                        stop=stop)
                    _atomic_json(outcome_path, {"timed_out": timed_out, "returncode": returncode})
                except CancelledError:
                    # The child may have written a native TIMEOUT during shutdown.
                    # A cancelled attempt is retried and must never be scored on resume.
                    shutil.rmtree(work / "native", ignore_errors=True)
                    raise
                finally:
                    _stop_descendants(token)
                    owner.unlink(missing_ok=True)
                native = _native_result(work, case_id)
            if outcome_path.exists():
                watchdog = json.loads(outcome_path.read_text())
                if watchdog["timed_out"]:
                    native.update(status="TIMEOUT", reason=f"wall timeout ({args.timeout_s:g} s)")
                elif not native:
                    native.update(status="ERROR", reason=f"runner exited {watchdog['returncode']} without a result")
            # Retry ONLY transient infrastructure/startup ERRORs (never PASS, FAIL, or TIMEOUT).
            if native.get("status") == "ERROR" and attempt < max_error_retries:
                if progress is not None:
                    progress.update(f"reintentando tras ERROR ({attempt + 1}/{max_error_retries}) · {case_id}")
                outcome_path.unlink(missing_ok=True)
                runner_log.unlink(missing_ok=True)
                shutil.rmtree(work / "native", ignore_errors=True)
                shutil.rmtree(work / "engine", ignore_errors=True)
                shutil.rmtree(work / "trace", ignore_errors=True)
                shutil.rmtree(work / "ros", ignore_errors=True)
                time.sleep(2.0)
                continue
            break
    trajectory = config.artifact(root, "trajectories", rep, "csv")
    trajectory.parent.mkdir(parents=True, exist_ok=True)
    source = _artifact_source(work, "trajectories", case_id, "csv")
    if source:
        shutil.copyfile(source, trajectory)
    else:
        trajectory.write_text(",".join(TRAJECTORY_FIELDS) + "\n", encoding="utf-8")
    video_error = ""
    bucket = _outcome_bucket(native.get("status", ""))
    keep_video = bool(video) and (args.video_mode != "outcome" or bucket not in seen_buckets)
    saved_video = None
    if video and not keep_video:
        video.unlink(missing_ok=True)
        video_ready = False
    elif video and config.simulator == "mujoco":
        target_video = (
            video.with_name(f"{video.stem}_{bucket}{video.suffix}")
            if args.video_mode == "outcome"
            else video
        )
        if progress is not None:
            progress.update(f"renderizando vídeo · {' '.join(config.key)} · rep{rep:02d}")
        video_ready, video_error = _render_mujoco(runtime, work, target_video, args.timeout_s, stop)
        if video_ready:
            saved_video = target_video
    else:
        video_ready = bool(video and native.get("video_path") and video.is_file() and video.stat().st_size)
        if video and video_ready:
            if args.video_mode == "outcome":
                target_video = video.with_name(f"{video.stem}_{bucket}{video.suffix}")
                video.replace(target_video)
                saved_video = target_video
            else:
                saved_video = video
        elif video and not video_ready:
            video_error = native.get("video_error") or "no finalized MP4"
    log = config.artifact(root, "logs", rep, "log")
    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open("wb") as stream:
        for path in (runner_log, _artifact_source(work, "logs", case_id, "log"),
                     work / "engine/isaac.log", work / "video.log"):
            if path and path.is_file():
                with path.open("rb") as source_stream:
                    shutil.copyfileobj(source_stream, stream)
    if getattr(args, "fidelity", "legacy") != "legacy":
        fidelity_dir = root.joinpath("fidelity", *config.key[:-1], f"{config.key[-1]}_rep{rep:02d}")
        for ext in ("localization.csv", "localization.odom.csv", "localization.parameters.json",
                    "localization.sensors.jsonl", "localization.amcl.jsonl", "simulation.json"):
            src = _artifact_source(work, "logs", case_id, ext)
            if src and src.is_file():
                fidelity_dir.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src, fidelity_dir / ext)
        rko_rig = next(iter(sorted(work.glob("native/*/logs/rko/rig.json"), reverse=True)), None)
        if rko_rig and rko_rig.is_file():
            fidelity_dir.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(rko_rig, fidelity_dir / "rko_rig.json")
        if getattr(args, "record_sensors", False):
            bag_dir = next(iter(sorted(work.glob("native/*/logs/measurements"), reverse=True)), None)
            if bag_dir and bag_dir.is_dir():
                shutil.copytree(bag_dir, fidelity_dir / "measurements", dirs_exist_ok=True)
    row = {field: native.get(field) for field in FIELDS if field not in TRAJECTORY_METRICS}
    row.update(zip(KEY_FIELDS, (*config.key, rep)))
    row.update(stage=args.stage, scenario_id=config.case["scenario_id"], trajectory_path=str(trajectory.relative_to(root)),
               video_path=str(saved_video.relative_to(root)) if (video_ready and saved_video is not None) else "",
               log_path=str(log.relative_to(root)), video_error=video_error,
               estimated_route_m=config.case["estimated_route_m"], ros_domain_id=domain)
    try:
        row.update(measure_trajectory(trajectory, config.case, config.robot, row))
    except ValueError as exc:
        row["reason"] = f"{row.get('reason') or ''} | trajectory metrics: {exc}".strip(" |")
    return row, work


def _preflight(simulator, runtime, env, suites, args):
    script = PREFLIGHT + """
import os
import shutil
assert shutil.which('ros2'), 'ros2 is required'
for package in ('rcpt_robot_interface', 'nav2_collision_monitor', 'nav2_lifecycle_manager', 'nav2_map_server'):
    get_package_prefix(package)
"""
    if simulator == "isaacsim" and "go2" in args.robots:
        script += f"from rcpt_isaacsim.go2 import assets\nassets(download={not args.dry_run!r})\n"
    if simulator == "mujoco":
        script += """
from rcpt_mujoco.suite_runner import _preflight
from rcpt_mujoco.suite import RunConfig
if os.environ.get('RCPT_EXPERIMENT_G1_ROOT'):
    _preflight(RunConfig(nlu_backend='rule'), Path(os.environ['RCPT_EXPERIMENT_G1_ROOT']))
"""
    if args.video_mode in ("first", "outcome"):
        if simulator == "isaacsim":
            script += f"assert shutil.which('ffmpeg'), 'ffmpeg is required for --video-mode {args.video_mode}'\n"
        else:
            script += "if not shutil.which('ffmpeg'): print('MuJoCo: FFmpeg missing; videos will report an error', file=sys.stderr)\n"
    settings = {**env, **_simulator_env(simulator)}
    if simulator == "mujoco":
        settings["RCPT_EXPERIMENT_G1_ROOT"] = str(args.g1_root) if "g1" in args.robots else ""
    subprocess.run(runtime.command(settings, "-c", script, runtime.package, *(suites[name] for name in args.envs)),
                   check=True)


def _run_configuration(config, root, runtime, env, suite, args, progress, stop):
    csv_path = root / "runs.csv"
    with lock(root.joinpath(".locks", *config.key).with_suffix(".lock"), stop=stop):
        with lock(root / ".checkpoint.lock", stop=stop):
            rows = read_rows(csv_path, recover=True)
        progress.sync(config, rows)
        while pending := scheduled(config, rows, args.reps, args.adaptive_max_reps):
            for rep in pending:
                if stop is not None and stop.is_set():
                    raise CancelledError()
                activity = f"rep{rep:02d} · {config.simulator} {config.robot} {config.approach} · {config.case['id']}"
                progress.update(f"ejecutando {activity}", config=config)
                try:
                    buckets = recorded_video_buckets(config, rows)
                    row, work = execute(config, rep, root, runtime, env, suite, args, progress, stop, buckets)
                    # Once the result exists, let it commit even during shutdown.
                    with lock(root / ".checkpoint.lock"):
                        _write_row(csv_path, row, FIELDS)
                    rows[(*config.key, str(rep))] = row
                    progress.sync(config, rows, resumed=False)
                    shutil.rmtree(work, ignore_errors=True)
                except BaseException:
                    progress.update(f"interrumpido {activity}", config=config, running=False)
                    raise
                progress.update(f"{row['status']} {activity}", config=config, running=False)


def _run_parallel(plan, worker, jobs, isaac_jobs, alpamayo_jobs):
    """Fill independent CPU, simulator and policy slots without queuing blocked workers."""
    stop = threading.Event()
    grouped = defaultdict(deque)
    for config in plan:
        grouped[config.simulator, config.approach != "nav2"].append(config)
    groups = deque(sorted(grouped.items()))
    active = {}
    counts = Counter()

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        try:
            while groups or active:
                while groups and len(active) < jobs:
                    for _ in range(len(groups)):
                        (simulator, uses_alpamayo), cases = groups.popleft()
                        if (simulator == "isaacsim" and counts["isaacsim"] >= isaac_jobs) or (
                                uses_alpamayo and counts["alpamayo"] >= alpamayo_jobs):
                            groups.append(((simulator, uses_alpamayo), cases))
                            continue
                        future = pool.submit(worker, cases.popleft(), stop)
                        active[future] = simulator, uses_alpamayo
                        counts[simulator] += 1
                        counts["alpamayo"] += uses_alpamayo
                        if cases:
                            groups.append(((simulator, uses_alpamayo), cases))
                        break
                    else:
                        break
                if active:
                    finished, _ = wait(active, return_when=FIRST_COMPLETED)
                    for future in finished:
                        simulator, uses_alpamayo = active.pop(future)
                        counts[simulator] -= 1
                        counts["alpamayo"] -= uses_alpamayo
                        future.result()
        finally:
            stop.set()


def detect_resources():
    """Detect available CPU threads, host RAM (GiB), and primary CUDA GPU VRAM (GiB)."""
    cpus = len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
    try:
        ram_gib = (os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")) / (1024 ** 3)
    except (ValueError, OSError, AttributeError):
        ram_gib = 16.0
    vram_gib = 0.0
    if shutil.which("nvidia-smi"):
        try:
            out = subprocess.check_output(
                ["nvidia-smi", "--query-gpu=memory.total", "--format=csv,noheader,nounits"],
                text=True, timeout=3.0, stderr=subprocess.DEVNULL,
            ).strip()
            first = out.splitlines()[0].strip() if out else ""
            if first:
                vram_gib = float(first) / 1024.0
        except (OSError, ValueError, subprocess.SubprocessError):
            vram_gib = 0.0
    return cpus, ram_gib, vram_gib


def _auto_or_positive(value):
    if value == "auto":
        return "auto"
    try:
        count = int(value)
    except ValueError:
        count = 0
    if not 1 <= count <= len(DOMAINS):
        raise argparse.ArgumentTypeError(f"expected auto or a number from 1 to {len(DOMAINS)}")
    return count


def resolve_parallelism(args, resources=None):
    """Compute OOM- and CPU-safe (jobs, isaacsim_jobs, alpamayo_jobs) from host hardware."""
    cpus, ram_gib, vram_gib = detect_resources() if resources is None else resources
    uses_alpamayo = bool(set(args.approaches) - {"nav2"})
    uses_mujoco = "mujoco" in args.simulators
    uses_isaac = "isaacsim" in args.simulators

    # Reserve ~7.5 GiB for Alpamayo BF16 server, ~1.5 GiB for MuJoCo EGL contexts, ~4.5 GiB per Isaac Sim instance.
    if args.isaacsim_jobs == "auto":
        if not uses_isaac or vram_gib <= 0:
            isaac_jobs = 1
        else:
            reserve_gib = (7.5 if uses_alpamayo else 1.5) + (1.5 if uses_mujoco else 0.0)
            isaac_jobs = max(1, int((vram_gib - reserve_gib) // 4.5))
    else:
        isaac_jobs = int(args.isaacsim_jobs)

    if args.jobs == "auto":
        cpu_slots = max(1, cpus // 3)  # ~3 threads per ROS 2 + Nav2 + simulator worker avoids timing starvation
        ram_slots = max(1, int(ram_gib // 4))
        jobs = min(len(DOMAINS), cpu_slots, ram_slots)
        if uses_isaac and not uses_mujoco:
            jobs = min(jobs, isaac_jobs)
    else:
        jobs = int(args.jobs)

    if args.alpamayo_jobs == "auto":
        # Single GPU serves Alpamayo (~140 ms/call) smoothly for up to 3 concurrent robots without starving control Hz.
        alpamayo_jobs = min(jobs, 3 if vram_gib >= 12.0 else 2)
    else:
        alpamayo_jobs = int(args.alpamayo_jobs)

    return max(1, jobs), max(1, isaac_jobs), max(1, alpamayo_jobs), (cpus, ram_gib, vram_gib)


def run(args):
    manifest = json.loads((args.suites_dir / f"{args.stage}_manifest.json").read_text())
    if manifest["stage"] != args.stage or manifest["robots"] != ROBOT_RADII:
        raise ValueError("suite manifest does not match the requested stage and robots")
    for case in manifest["cases"]:
        if case["scenario_id"] not in SCENARIOS or Path(case["id"]).name != case["id"]:
            raise ValueError(f"invalid case in manifest: {case['id']}")
    plan = list(configurations(manifest, args))
    if not plan or set(getattr(args, "case_ids", ())) - {config.case["id"] for config in plan}:
        raise ValueError("the requested case filters match no configurations or exclude one of the case IDs")
    if set(args.simulators) == set(SIMULATORS) and "hall_mu" in args.envs:
        shared_hall_map()
    if not args.dry_run:
        print(f"[{args.stage}] Preparando entornos y suites…", file=sys.stderr, flush=True)
    runtimes = {name: runtime_for(name, args) for name in dict.fromkeys(args.simulators)}
    root = args.output_dir / args.stage
    env, suites = _prepare(args, manifest, root)
    for simulator, runtime in runtimes.items():
        if not args.dry_run:
            print(f"[{args.stage}] Validando {simulator}…", file=sys.stderr, flush=True)
        _preflight(simulator, runtime, env, suites, args)
    if set(args.approaches) - {"nav2"}:
        if not args.dry_run:
            print(f"[{args.stage}] Comprobando el servidor de Alpamayo…", file=sys.stderr, flush=True)
        try:
            _health(args.alpamayo_url, args.alpamayo_model)
        except RuntimeError as exc:
            if not args.dry_run:
                raise
            print(f"Dry-run dependency pending: {exc}", file=sys.stderr)
    if args.dry_run:
        for config in plan:
            runtime = runtimes[config.simulator]
            suite = suites[config.case["environment"]]
            for rep in range(1, (args.adaptive_max_reps or args.reps) + 1):
                command, work, video, *_ = command_for(config, rep, root, runtime, env, suite, args)
                print(("CONDITIONAL " if rep > args.reps else "") + shlex.join(command))
                if video and config.simulator == "mujoco":
                    print("REPLAY " + shlex.join(replay_command(runtime, work, video)))
        return 0

    csv_path = root / "runs.csv"
    with lock(root / ".checkpoint.lock"):
        rows = read_rows(csv_path, recover=True)
    pending = [config for config in plan if scheduled(config, rows, args.reps, args.adaptive_max_reps)]
    jobs, isaac_jobs, alpamayo_jobs, (cpus, ram_gib, vram_gib) = resolve_parallelism(args)
    if jobs > 1:
        print(
            f"[{args.stage}] Hardware: {cpus} CPUs, {ram_gib:.0f} GiB RAM, {vram_gib:.1f} GiB VRAM · "
            f"Paralelismo: {jobs} jobs (Isaac Sim: {isaac_jobs}, Alpamayo: {alpamayo_jobs}) · "
            f"Vídeo: {args.video_mode}",
            file=sys.stderr, flush=True,
        )
    with RunProgress(args.stage, plan, args, rows) as progress:
        def worker(config, stop):
            return _run_configuration(config, root, runtimes[config.simulator], env,
                                      suites[config.case["environment"]], args, progress, stop)

        if jobs == 1:
            for config in pending:
                worker(config, None)
        elif pending:
            _run_parallel(pending, worker, jobs, isaac_jobs, alpamayo_jobs)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("pilot", "full"), required=True)
    for name, choices in (
        ("simulators", SIMULATORS),
        ("robots", tuple(ROBOT_RADII)),
        ("envs", ENVIRONMENTS),
        ("approaches", tuple(APPROACHES)),
        ("scenarios", SCENARIOS),
    ):
        parser.add_argument(f"--{name}", nargs="+", choices=choices, default=choices)
    parser.add_argument("--case-id", dest="case_ids", action="append", default=[], help="select a case; repeat to select multiple")
    parser.add_argument("--reps", type=int)
    parser.add_argument("--jobs", type=_auto_or_positive, default="auto",
                        help="parallel configurations (number or auto; default: auto from CPU/RAM)")
    parser.add_argument("--isaacsim-jobs", type=_auto_or_positive, default="auto",
                        help="maximum concurrent Isaac Sim configurations (number or auto from GPU VRAM)")
    parser.add_argument("--alpamayo-jobs", type=_auto_or_positive, default="auto",
                        help="maximum concurrent configurations using Alpamayo (number or auto)")
    parser.add_argument("--adaptive-max-reps", type=int)
    parser.add_argument("--video-mode", choices=("outcome", "first", "none"), default="outcome",
                        help="outcome (default): 1 PASS + 1 FAIL video if both occur, else 1 video; first: rep 1 only; none: off")
    parser.add_argument("--alpamayo-url", default="http://127.0.0.1:8090")
    parser.add_argument("--alpamayo-model", default=MODEL)
    parser.add_argument("--timeout-s", type=float, default=2400,
                        help="wall-clock watchdog for stalled workers, independent of the suite arrival deadline")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--suites-dir", type=Path, default=SUITES)
    parser.add_argument("--conda-root", type=Path, default=Path.home() / "miniconda3")
    parser.add_argument("--mujoco-env", default="receptionist-mujoco")
    parser.add_argument("--mujoco-install", type=Path)
    parser.add_argument("--g1-root", type=Path, default=REPO / "receptionist_mujoco/assets/unitree_rl_gym")
    parser.add_argument("--isaacsim-env", default="receptionist-mujoco")
    parser.add_argument("--isaac-engine-env", default="receptionist-isaacsim")
    parser.add_argument("--isaacsim-install", type=Path)
    parser.add_argument("--resume", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--fidelity", choices=("legacy", "standard", "low", "high"), default="legacy",
                        help="perception/localization fidelity (standard/legacy=ground-truth baseline, low=ground_truth, high=sensor_based; auto-selects G1 rko_slam / Go2 point_lio_amcl)")
    parser.add_argument("--fidelity-config", default="", help="override centralized fidelity.yaml path")
    parser.add_argument("--sensor-seed", type=int, default=None,
                        help="optional base deterministic seed for simulated sensors (rep 1 uses seed, rep N uses seed+N-1)")
    parser.add_argument("--record-sensors", action="store_true",
                        help="record lossless ROS 2 sensor bags inside run work directories (high disk usage)")
    args = parser.parse_args(argv)
    if args.fidelity == "standard":
        args.fidelity = "legacy"
    if args.sensor_seed is not None and args.sensor_seed < 0:
        parser.error("--sensor-seed must be a nonnegative integer")
    if args.reps is None:
        args.reps = 1 if args.stage == "pilot" else 3
    if args.reps < 1 or not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error("--reps and --timeout-s must be positive")
    if args.adaptive_max_reps is not None and (args.stage != "full" or args.adaptive_max_reps <= args.reps):
        parser.error("--adaptive-max-reps must exceed --reps and is available for the full stage")
    try:
        url = urlsplit(args.alpamayo_url)
        if (url.scheme not in ("http", "https") or not url.hostname or url.username is not None
                or url.port == 0 or url.query or url.fragment):
            raise ValueError("invalid Alpamayo HTTP(S) base URL")
        for attr in ("output_dir", "suites_dir", "conda_root", "mujoco_install", "isaacsim_install", "g1_root"):
            if value := getattr(args, attr):
                setattr(args, attr, value.expanduser().resolve())
        return run(args)
    except KeyboardInterrupt:
        print("Experimento interrumpido. Las repeticiones ya guardadas se conservarán al reanudar.", file=sys.stderr)
        return 130
    except (ValueError, KeyError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Experiment error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
