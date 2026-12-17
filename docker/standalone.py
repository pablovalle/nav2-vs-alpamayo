#!/opt/conda/envs/receptionist-isaacsim/bin/python
"""Run the navigation study and its local Alpamayo server in one container."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from urllib.request import urlopen


REPOSITORY = Path("/opt/receptionist")
ENTRYPOINT = "/opt/entrypoint.sh"
ALPAMAYO_PYTHON = "/opt/conda/envs/alpamayo/bin/python"
HEALTH_TIMEOUT_S = 1800


def _stop(process, sig=signal.SIGTERM, timeout=5):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, sig)
        process.wait(timeout=timeout)
    except ProcessLookupError:
        process.wait()
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def _relay_alpamayo_output(stream, log, show_terminal):
    terminal = sys.stdout.buffer
    with stream, log:
        while chunk := os.read(stream.fileno(), 65536):
            log.write(chunk)
            if terminal is not None and show_terminal.is_set():
                try:
                    terminal.write(chunk)
                    terminal.flush()
                except OSError:
                    terminal = None


def _wait_for_alpamayo(process, log_path):
    deadline = time.monotonic() + HEALTH_TIMEOUT_S
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"Alpamayo terminó con código {process.returncode}. Consulta {log_path}")
        try:
            with urlopen(os.environ["RCPT_ALPAMAYO_URL"] + "/health", timeout=3):
                return
        except OSError:
            time.sleep(2)
    raise RuntimeError(f"Alpamayo no arrancó a tiempo. Consulta {log_path}")


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("pilot", "full", "analyze", "check-isaac"))
    options, extra = parser.parse_known_args()
    try:
        for name in ("HOME", "XDG_CACHE_HOME", "HF_HOME", "RCPT_RESULTS_ROOT"):
            Path(os.environ[name]).mkdir(parents=True, exist_ok=True)
        (Path(os.environ["XDG_CACHE_HOME"]) / "nvidia").mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"No se pudo preparar el volumen de trabajo: {exc}", file=sys.stderr)
        return 2

    command = ["/bin/bash", ENTRYPOINT]
    if options.command in ("analyze", "check-isaac"):
        os.chdir(REPOSITORY)
        os.execv(command[0], [*command, options.command, *extra])

    extra_parser = argparse.ArgumentParser(add_help=False)
    extra_parser.add_argument("--approaches", nargs="+")
    extra_parser.add_argument("--simulators", nargs="+", default=("mujoco", "isaacsim"))
    extra_parser.add_argument("--dry-run", action="store_true")
    study_options, _ = extra_parser.parse_known_args(extra)
    if (not study_options.dry_run and "isaacsim" in study_options.simulators
            and os.environ.get("ISAAC_EULA_ACCEPTED") != "YES"):
        parser.error("Configura ISAAC_EULA_ACCEPTED=YES tras aceptar la licencia de NVIDIA")
    command += ["run", "--stage", options.command, "--jobs", "auto", "--video-mode", "first",
                *extra]
    if study_options.dry_run or study_options.approaches == ["nav2"]:
        os.chdir(REPOSITORY)
        os.execv(command[0], command)

    signal.signal(signal.SIGTERM, _interrupt)
    log_path = Path(os.environ["RCPT_RESULTS_ROOT"]) / "alpamayo.log"
    alpamayo_env = os.environ.copy()
    alpamayo_env.setdefault("HF_HUB_DISABLE_XET", "1")
    alpamayo_env.setdefault("TQDM_POSITION", "-1")
    show_terminal = threading.Event()
    show_terminal.set()
    server = experiment = relay = log = None
    try:
        log = log_path.open("ab", buffering=0)
        print(f"Arrancando Alpamayo. Log en {log_path}", flush=True)
        server = subprocess.Popen(
            [ALPAMAYO_PYTHON, "scripts/alpamayo_server.py", "--host", "127.0.0.1", "--port", "8090",
             "--device", "cuda", "--embodiment", "indoor"],
            cwd=REPOSITORY, env=alpamayo_env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        relay = threading.Thread(
            target=_relay_alpamayo_output, args=(server.stdout, log, show_terminal), daemon=True,
        )
        relay.start()
        _wait_for_alpamayo(server, log_path)
        show_terminal.clear()
        print("Alpamayo listo. Arrancando los experimentos.", flush=True)
        experiment = subprocess.Popen(command, cwd=REPOSITORY, start_new_session=True)
        return experiment.wait()
    except KeyboardInterrupt:
        _stop(experiment, sig=signal.SIGINT, timeout=60)
        return 130
    except (OSError, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 2
    finally:
        _stop(server)
        if relay is not None and relay.ident is not None:
            relay.join(timeout=5)
        elif log is not None:
            log.close()


if __name__ == "__main__":
    raise SystemExit(main())
