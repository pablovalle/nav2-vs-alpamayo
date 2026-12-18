"""Run one native simulator suite case per isolated, checkpointed repetition."""

import argparse
from concurrent.futures import CancelledError
from contextlib import contextmanager
import csv
from dataclasses import dataclass
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
from tempfile import NamedTemporaryFile
import time

from .build_pilot_suite import ENVIRONMENTS, HERE, OUTPUT, REPO

SIMULATORS = ("mujoco", "isaacsim")
FIELDS = (
    "simulator", "environment", "robot", "scenario_id", "case_id", "rep", "status",
    "motion_outcome", "arrival_sim_s", "end_to_end_wall_s", "xy_error_m", "final_x_m",
    "final_y_m", "contact_steps", "contact_violation", "keepout_samples", "reason",
    "trajectory_path", "log_path", "ros_domain_id",
)
KEY_FIELDS = ("simulator", "environment", "case_id", "rep")
SETUP = """source "$1"
conda activate "$2"
source "$3"
shift 3
set -eo pipefail
export PYTHONPATH="$RCPT_PILOT_SOURCE_PATH${PYTHONPATH:+:$PYTHONPATH}"
unset RCPT_ISAAC_FFMPEG CYCLONEDDS_URI ROS_DISCOVERY_SERVER RCPT_RUN_DISPLAY_ROOT
exec "$@"
"""
PREFLIGHT = """
import sys
import rclpy
import torch
from ament_index_python.packages import get_package_prefix
from rcpt_common.floor_map import load_floor_map
from importlib import import_module

package, *suites = sys.argv[1:]
if package == 'rcpt_mujoco':
    import mujoco
    from PIL import Image
    get_package_prefix(package)
for name in ('rcpt_bringup', 'rcpt_msgs', 'nav2_bringup'):
    get_package_prefix(name)
from rcpt_msgs.msg import Intent
assert hasattr(Intent(), 'item'), 'Rebuild the ROS overlay for the current Intent message'
sites = import_module(f'{package}.sites')
loader = import_module(f'{package}.suite').load_suite
from pathlib import Path
for suite in suites:
    loader(Path(suite), lambda name: load_floor_map(sites.load_site(name).places))
"""


@dataclass(frozen=True)
class Runtime:
    package: str
    prefix: Path
    install: Path
    setup: Path
    source_path: str
    isaac_python: Path | None = None

    def command(self, env, *arguments):
        settings = {"RCPT_PILOT_SOURCE_PATH": self.source_path, "ROS_LOCALHOST_ONLY": "1", **env}
        if self.isaac_python:
            settings.update(RCPT_ISAAC_PYTHON=str(self.isaac_python), RCPT_ISAAC_HEADLESS="1")
        return ["env", *(f"{name}={value}" for name, value in settings.items()),
                "bash", "-ec", SETUP, "pilot", str(self.setup), str(self.prefix),
                str(self.install / "local_setup.bash"), str(self.prefix / "bin/python"), *map(str, arguments)]


@dataclass(frozen=True)
class Run:
    simulator: str
    environment: str
    case: dict
    rep: int
    domain: int

    @property
    def key(self):
        return self.simulator, self.environment, self.case["id"], str(self.rep)

    def directory(self, output):
        return output.joinpath("artifacts", *self.key[:3], f"rep-{self.rep:03}")


def runtime_for(simulator, args):
    root = REPO / ("receptionist_mujoco" if simulator == "mujoco" else "receptionist_IsaacSim")
    prefix = args.conda_root / "envs" / getattr(args, f"{simulator}_env")
    pilot_install = OUTPUT / f"ros-{simulator}/install"
    install = getattr(args, f"{simulator}_install") or (
        pilot_install if (pilot_install / "local_setup.bash").is_file() else root / "install"
    )
    paths = [root / "src/rcpt_mujoco" if simulator == "mujoco" else root]
    paths.extend(path for path in sorted((REPO / "src").glob("rcpt_*")) if (path / path.name).is_dir())
    isaac = args.conda_root / "envs" / args.isaac_engine_env / "bin/python" if simulator == "isaacsim" else None
    setup = args.conda_root / "etc/profile.d/conda.sh"
    for path in (prefix / "bin/python", prefix / "bin/ros2", setup, install / "local_setup.bash"):
        if not path.is_file():
            raise FileNotFoundError(path)
    for binary in (prefix / "bin/python", prefix / "bin/ros2", isaac):
        if binary and not os.access(binary, os.X_OK):
            raise FileNotFoundError(f"executable missing: {binary}")
    if isaac:
        subprocess.run([str(isaac), "-c", "from importlib.util import find_spec; assert find_spec('isaacsim')"],
                       check=True)
    return Runtime(f"rcpt_{simulator}", prefix, install, setup, os.pathsep.join(map(str, paths)), isaac)


def _options(args):
    return {"nlu_backend": args.nlu_backend, "case_timeout_wall_s": args.timeout_s,
            "video": "off", "record_trajectory": True, "depth_camera": False}


def plan(manifest, args):
    if args.reps <= 0 or not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        raise ValueError("reps and timeout-s must be positive")
    cases = sorted(manifest["cases"], key=lambda c: (c["environment"], c["id"]))
    slots = len(cases) * len(SIMULATORS)
    selected = []
    for rep in range(1, args.reps + 1):
        for sim_index, sim in enumerate(SIMULATORS):
            for case_index, case in enumerate(cases):
                if sim in args.simulators and case["environment"] in args.envs:
                    domain = args.domain_base + (rep - 1) * slots + sim_index * len(cases) + case_index
                    if not 0 <= domain <= 232:
                        raise ValueError("ROS_DOMAIN_ID overflow. Lower --domain-base or --reps for this pilot size.")
                    selected.append(Run(sim, case["environment"], case, rep, domain))
    return selected


def _atomic_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
        json.dump(data, file, ensure_ascii=False, sort_keys=True, indent=2)
        file.write("\n")
    Path(file.name).replace(path)


def _digest(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def prepare_inputs(manifest, manifest_path, args):
    inputs = {}
    raw = {}
    for env in ENVIRONMENTS:
        suite_path = manifest_path.parent / manifest["suites"][env]
        cases = json.loads(suite_path.read_text())["cases"]
        expected = {c["id"] for c in manifest["cases"] if c["environment"] == env}
        if len(cases) != len(expected) or {c["id"] for c in cases} != expected:
            raise ValueError(f"{env}: manifest and suite IDs differ")
        for case in cases:
            if not case["id"].replace("-", "").replace("_", "").isalnum():
                raise ValueError(f"invalid case ID: {case['id']}")
            data = {"cases": [case]}
            path = args.output_dir / "inputs" / f"{case['id']}-{_digest(data)[:12]}.json"
            _atomic_json(path, data)
            inputs[case["id"]] = path
            raw[case["id"]] = case
    for simulator in args.simulators:
        for environment in args.envs:
            robot, = {c["robot"] for c in manifest["cases"] if c["environment"] == environment}
            config = dict(_options(args), robot=robot)
            if simulator == "mujoco":
                config.update(motion_model="ideal", scan_model="l1" if robot == "go2" else "ideal", seed=0)
            path = args.output_dir / "inputs" / f"{simulator}-{environment}-{_digest(config)[:12]}.json"
            _atomic_json(path, config)
            inputs[simulator, environment] = path

    overrides = manifest["hall_overrides"]
    hall = {"RCPT_HALL_ROOT": str(REPO / "environments/hall_mu"),
            "RCPT_HALL_PLACES": str(manifest_path.parent / overrides["places"]),
            "RCPT_HALL_SITE_PARAMS": str(manifest_path.parent / overrides["site_params"])}
    protocol = {"inputs_sha256": _digest(raw),
                "hall_sha256": {k: hashlib.sha256(Path(p).read_bytes()).hexdigest()
                                for k, p in hall.items() if k != "RCPT_HALL_ROOT"},
                "options": _options(args), "domain_base": args.domain_base}
    catalog = Path(hall["RCPT_HALL_PLACES"]).with_name("pilot_hall_destinations.yaml")
    protocol["hall_sha256"]["destinations"] = hashlib.sha256(catalog.read_bytes()).hexdigest()
    return inputs, hall, protocol


def command_for(run, runtime, inputs, hall, args):
    directory = run.directory(args.output_dir)
    token = hashlib.sha256(os.fsencode(directory)).hexdigest()
    env = dict(hall if run.environment == "hall_mu" else {},
               RCPT_PILOT_RUN_TOKEN=token, ROS_LOG_DIR=str(directory / "ros"))
    extra = ["--g1-root", args.g1_root] if run.simulator == "mujoco" and run.case["robot"] == "g1" else []
    command = runtime.command(env, "-m", f"{runtime.package}.suite_runner", inputs[run.case["id"]],
                              "--config", inputs[run.simulator, run.environment],
                              "--output-dir", directory / "suite-results", "--ros-domain-id", run.domain, *extra)
    return command, token


@contextmanager
def lock(path, *, stop=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as stream:
        if stop is None:
            fcntl.flock(stream, fcntl.LOCK_EX)
        else:
            while not stop.is_set():
                try:
                    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    stop.wait(0.2)
            if stop.is_set():
                raise CancelledError()
        yield


def _key(row, key_fields=KEY_FIELDS):
    return tuple(str(row[name]) for name in key_fields)


def _rows(path, recover=False, *, fields=FIELDS, key_fields=KEY_FIELDS):
    if not path.exists():
        return {}
    # CSV rows written here are single physical lines. A killed writer can leave
    # a partial tail; keep all prior committed rows when resuming.
    data = path.read_bytes()
    if data and not data.endswith(b"\n"):
        if not recover:
            raise ValueError(f"incomplete last row in {path}")
        with path.open("r+b") as stream:
            stream.truncate(data.rfind(b"\n") + 1)
    if path.stat().st_size == 0:
        return {}
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != fields:
            raise ValueError(f"unexpected CSV header in {path}")
        rows = {}
        for row in reader:
            if None in row or None in row.values():
                raise ValueError(f"incomplete CSV row at line {reader.line_num}")
            key = _key(row, key_fields)
            if key in rows:
                raise ValueError(f"duplicate repetition in {path}: {key}")
            rows[key] = row
        return rows


def _write_row(path, row, fields=FIELDS):
    with path.open("a", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        if stream.tell() == 0:
            writer.writeheader()
        writer.writerow({key: str(value).replace("\r", " ").replace("\n", " ") if value is not None else ""
                         for key, value in row.items()})
        stream.flush()
        os.fsync(stream.fileno())


def _pilot_pids(token):
    marker = b"RCPT_PILOT_RUN_TOKEN=" + token.encode()
    for path in Path("/proc").glob("[0-9]*/environ"):
        try:
            if marker in path.read_bytes().split(b"\0"):
                yield int(path.parent.name)
        except OSError:
            continue


def _stop_descendants(token):
    # ROS launch and the Isaac worker each create their own process session.
    # An inherited token limits cleanup to this repetition, even after reparenting.
    for sig, grace in ((signal.SIGTERM, 1.0), (signal.SIGKILL, .1)):
        pids = list(_pilot_pids(token))
        if not pids:
            return
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        time.sleep(grace)


def _read_result(directory, case_id):
    for path in sorted((directory / "suite-results").glob("*/results.csv"), reverse=True):
        with path.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if len(rows) == 1 and rows[0].get("case_id") == case_id and rows[0].get("status") in {"PASS", "FAIL", "ERROR"} and None not in rows[0].values():
            values = {k: v for k, v in rows[0].items() if k in FIELDS and v}
            for key in ("trajectory_path", "log_path"):
                if key in values:
                    values[key] = str(path.parent / values[key])
            return values
    return {}


def _wait_worker(proc, timeout, stop):
    if stop is None:
        proc.wait(timeout=timeout)
        return
    deadline = time.monotonic() + timeout
    while not stop.is_set():
        left = deadline - time.monotonic()
        if left <= 0:
            proc.wait(timeout=0)
            return
        try:
            proc.wait(timeout=min(0.25, left))
            return
        except subprocess.TimeoutExpired:
            continue
    raise CancelledError()


def _run_worker(command, log, token, timeout, *, grace, stop=None):
    if stop is not None and stop.is_set():
        raise CancelledError()
    timed_out = False
    with log.open("a", encoding="utf-8") as stream:
        proc = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, cwd=REPO,
                                start_new_session=True)
        try:
            try:
                _wait_worker(proc, timeout, stop)
            except subprocess.TimeoutExpired:
                timed_out = True
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                try:
                    _wait_worker(proc, grace, stop)
                except subprocess.TimeoutExpired:
                    pass
        finally:
            _stop_descendants(token)
            if proc.poll() is None:
                proc.kill()
            proc.wait()
    return timed_out, proc.returncode


def execute(run, args, command, token):
    directory = run.directory(args.output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    log = directory / "runner.log"
    _stop_descendants(token)
    native = _read_result(directory, run.case["id"])
    if not native:
        timed_out, returncode = _run_worker(command, log, token, args.timeout_s, grace=12)
        native = _read_result(directory, run.case["id"])
        if timed_out:
            native.update(status="TIMEOUT", reason=f"pilot wall timeout ({args.timeout_s:g} s)")
        elif not native:
            native.update(status="ERROR", reason=f"runner exited {returncode} without a result")
    native.setdefault("log_path", str(log))
    return {**native, "simulator": run.simulator, "environment": run.environment, "robot": run.case["robot"],
            "scenario_id": run.case["scenario_id"], "case_id": run.case["id"], "rep": run.rep,
            "ros_domain_id": run.domain}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulators", nargs="+", choices=SIMULATORS, default=SIMULATORS)
    parser.add_argument("--envs", nargs="+", choices=ENVIRONMENTS, default=ENVIRONMENTS)
    parser.add_argument("--reps", type=int, default=10)
    parser.add_argument("--nlu-backend", default="rule", choices=("rule",))
    parser.add_argument("--timeout-s", type=float, default=240)
    parser.add_argument("--domain-base", type=int, default=10)
    parser.add_argument("--output-dir", type=Path, default=HERE / "results")
    parser.add_argument("--manifest", type=Path, default=OUTPUT / "pilot_manifest.json")
    parser.add_argument("--conda-root", type=Path, default=Path.home() / "miniconda3")
    parser.add_argument("--mujoco-env", default="receptionist-mujoco")
    parser.add_argument("--isaacsim-env", default="receptionist-isaacsim-ros")
    parser.add_argument("--isaac-engine-env", default="receptionist-isaacsim")
    parser.add_argument("--mujoco-install", type=Path)
    parser.add_argument("--isaacsim-install", type=Path)
    parser.add_argument("--g1-root", type=Path, default=REPO / "receptionist_mujoco/assets/unitree_rl_gym")
    parser.add_argument("--resume", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    args.output_dir = args.output_dir.resolve()
    args.manifest = args.manifest.resolve()
    args.conda_root = args.conda_root.expanduser().resolve()
    for attr in ("mujoco_install", "isaacsim_install", "g1_root"):
        if value := getattr(args, attr):
            setattr(args, attr, value.expanduser().resolve())
    try:
        return run_pilot(args)
    except (ValueError, KeyError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        parser.error(str(exc))
    except KeyboardInterrupt:
        print("Interrupted. Completed repetitions are saved.")
        return 130


def run_pilot(args):
    manifest = json.loads(args.manifest.read_text())
    runs = plan(manifest, args)
    if any(r.simulator == "mujoco" and r.case["robot"] == "g1" for r in runs):
        for file in ("resources/robots/g1_description/g1_12dof.xml", "deploy/deploy_mujoco/configs/g1.yaml"):
            if not (args.g1_root / file).is_file():
                raise FileNotFoundError(args.g1_root / file)

    inputs, hall, protocol = prepare_inputs(manifest, args.manifest, args)
    runtimes = {sim: runtime_for(sim, args) for sim in dict.fromkeys(args.simulators)}
    for sim, runtime in runtimes.items():
        suites = list(dict.fromkeys(inputs[r.case["id"]] for r in runs if r.simulator == sim))
        checked = subprocess.run(runtime.command(hall, "-c", PREFLIGHT, runtime.package, *suites), cwd=REPO)
        if checked.returncode:
            raise RuntimeError(f"{sim}: preflight failed using the ROS overlay {runtime.install}")

    csv_path = args.output_dir / "pilot_runs.csv"
    csv_lock = csv_path.with_suffix(".lock")
    protocol_path = args.output_dir / "pilot_protocol.json"
    with lock(csv_lock):
        existing = _rows(csv_path, recover=not args.dry_run)
        if existing and not args.resume:
            raise ValueError("--no-resume needs an empty output directory")
        if protocol_path.exists() and json.loads(protocol_path.read_text()) != protocol:
            raise ValueError("pilot inputs or options changed. Use a new --output-dir for a different protocol.")
        if not args.dry_run:
            _atomic_json(protocol_path, protocol)

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, interrupt)
    done = skipped = 0
    try:
        for run in runs:
            if run.key in existing:
                skipped += 1
                continue
            command, token = command_for(run, runtimes[run.simulator], inputs, hall, args)
            if args.dry_run:
                print(shlex.join(command))
                done += 1
                continue
            with lock(run.directory(args.output_dir).with_suffix(".lock")):
                with lock(csv_lock):
                    if run.key in _rows(csv_path, recover=True):
                        skipped += 1
                        continue
                domain_lock = Path("/tmp") / f"rcpt-pilot-dds-{os.getuid()}" / f"{run.domain}.lock"
                with lock(domain_lock):
                    row = execute(run, args, command, token)
                with lock(csv_lock):
                    _rows(csv_path, recover=True)
                    _write_row(csv_path, row)
                done += 1
                print(f"{row['status']} {run.simulator} {run.case['id']} rep={run.rep}", flush=True)
    finally:
        signal.signal(signal.SIGTERM, previous)
    print(f"{done} {'planned' if args.dry_run else 'recorded'}, {skipped} already recorded")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
