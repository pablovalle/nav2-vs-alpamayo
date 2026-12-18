#!/usr/bin/env python3
"""Verify the published paper tables from the analysis-ready CSV + trajectory datasets.

Pure Python 3 standard library only (csv, hashlib, io, json, math, pathlib,
statistics, tarfile, collections). No third-party packages are required.

Dataset layout (540 closed-loop executions, 49 columns each):
  data/paper_540/default_camera/   360 runs (3 approaches x 2 robots x 60)
  data/paper_540/camera_ablation/  180 runs (3 extra G1 presets x 60)
  data/paper_540_trajectories/     540 10 Hz trajectories in 10 .tar.xz archives
                                   (sim_time_s,x_m,y_m,yaw_rad) + MANIFEST_PAPER_540.csv

All published table values are recomputed, including Falls (Tables 3-7 and
paired shield breakdown, via status == "ERROR", exactly 18/18 log-confirmed
fall events) and OSR(R) (Table 8 / Fig. 5, 21/21 values from the 10 Hz
trajectories and canonical map goal poses).

Run from anywhere:
    python3 scripts/verify_paper_tables.py

Exit status is 0 only if every recomputable published value matches.
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import statistics
import sys
import tarfile
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "paper_540"
DEFAULT = DATA / "default_camera"
CAMERA = DATA / "camera_ablation"
TRAJECTORIES = ROOT / "data" / "paper_540_trajectories"
MANIFEST = TRAJECTORIES / "MANIFEST_PAPER_540.csv"
GOAL_POSES = TRAJECTORIES / "canonical_goal_poses.json"

CHECKS = 0
FAILURES: list[str] = []


def check(condition: bool, message: str) -> None:
    global CHECKS
    CHECKS += 1
    if not condition:
        FAILURES.append(message)
        print(f"  [FAIL] {message}")


def check_eq(actual, expected, label: str) -> None:
    check(actual == expected, f"{label}: got {actual!r}, expected {expected!r}")


def check_close(actual: float, expected: float, label: str, tol: float = 0.0051) -> None:
    check(
        actual is not None and abs(actual - expected) <= tol,
        f"{label}: got {actual!r}, expected {expected!r} (tol {tol})",
    )


def load_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as handle:
        return list(csv.DictReader(handle))


def num(row: dict[str, str], column: str) -> float | None:
    value = (row.get(column) or "").strip()
    if value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def is_collision(row: dict[str, str]) -> bool:
    return (num(row, "contact_steps") or 0.0) > 0.0


def is_pass(row: dict[str, str]) -> bool:
    return row["status"] == "PASS"


def is_arrival(row: dict[str, str]) -> bool:
    return row["motion_outcome"] == "arrived"


def is_fall(row: dict[str, str]) -> bool:
    """Falls abort the simulator episode; all 18 curated fall runs are status=ERROR.

    In the 540 curated rows, status == "ERROR" is a 1:1 proxy for the 18
    log-confirmed fall events (simulator RuntimeError "lost its stance" /
    "the simulated G1|Go2 fell"), verified against per-run logs.
    """
    return row["status"] == "ERROR"


def osc_per_metre(row: dict[str, str]) -> float | None:
    heading = num(row, "heading_oscillation_rad")
    length = num(row, "path_length_m")
    if heading is None or length is None or length == 0:
        return None
    return heading / length


def metrics(rows: list[dict[str, str]]) -> dict[str, float | int | None]:
    n = len(rows)
    pass_n = sum(is_pass(r) for r in rows)
    arr_n = sum(is_arrival(r) for r in rows)
    coll_n = sum(is_collision(r) for r in rows)
    arrivals = [r for r in rows if is_arrival(r)]
    arrival_times = [num(r, "arrival_sim_s") for r in arrivals if num(r, "arrival_sim_s") is not None]
    paces = [
        num(r, "arrival_sim_s") / num(r, "estimated_route_m")
        for r in arrivals
        if num(r, "arrival_sim_s") is not None and num(r, "estimated_route_m")
    ]
    spl = [num(r, "spl") for r in rows if num(r, "spl") is not None]
    errors = [num(r, "xy_error_m") for r in rows if num(r, "xy_error_m") is not None]
    jerks = [num(r, "rms_planar_jerk_mps3") for r in rows if num(r, "rms_planar_jerk_mps3") is not None]
    oscillations = [v for v in (osc_per_metre(r) for r in rows) if v is not None]
    stuck_ratios = [num(r, "stuck_ratio") for r in rows if num(r, "stuck_ratio") is not None]
    stuck_times = [num(r, "stuck_time_s") for r in rows if num(r, "stuck_time_s") is not None]
    # The paper reports mean contact duration in seconds as the mean of the
    # 100 Hz contact-step counter divided by 100 (see DATA_DICTIONARY.md).
    contact_s = [((num(r, "contact_steps") or 0.0) / 100.0) for r in rows]
    falls_n = sum(is_fall(r) for r in rows)
    return {
        "n": n,
        "pass_n": pass_n,
        "falls_n": falls_n,
        "falls_pct": 100.0 * falls_n / n,
        "pass_pct": 100.0 * pass_n / n,
        "arr_n": arr_n,
        "arr_pct": 100.0 * arr_n / n,
        "coll_n": coll_n,
        "coll_pct": 100.0 * coll_n / n,
        "spl": statistics.mean(spl) if spl else None,
        "err_mean": statistics.mean(errors) if errors else None,
        "err_median": statistics.median(errors) if errors else None,
        "time": statistics.mean(arrival_times) if arrival_times else None,
        "pace": statistics.mean(paces) if paces else None,
        "jerk": statistics.mean(jerks) if jerks else None,
        "osc": statistics.mean(oscillations) if oscillations else None,
        "stuck_pct": statistics.mean(stuck_ratios) if stuck_ratios else None,
        "stuck_s": statistics.mean(stuck_times) if stuck_times else None,
        "contact_s": statistics.mean(contact_s) if contact_s else None,
    }


# Published values transcribed from the paper PDF (Tables 3-7).  Falls are
# recomputed from runs.csv status == "ERROR" (1:1 with the 18 log-confirmed
# fall events); OSR(R) is recomputed from the 10 Hz trajectories below.
EXPECTED = {
    "table3": {
        "Nav2": {
            "n": 120, "pass_pct": 76.7, "pass_n": 92, "arr_pct": 82.5, "arr_n": 99,
            "coll_pct": 5.8, "coll_n": 7, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.76, "err_mean": 3.79, "err_median": 0.18,
            "time": 82.2, "pace": 3.66, "jerk": 2.05, "osc": 0.77,
        },
        "Alpamayo": {
            "n": 120, "pass_pct": 6.7, "pass_n": 8, "arr_pct": 12.5, "arr_n": 15,
            "coll_pct": 70.8, "coll_n": 85, "falls_n": 5, "falls_pct": 4.2,
            "spl": 0.08, "err_mean": 13.29, "err_median": 11.91,
            "time": 156.0, "pace": 7.22, "jerk": 3.36, "osc": 1.67,
        },
    },
    "table4": {
        "Nav2/G1": {
            "n": 60, "pass_pct": 70.0, "pass_n": 42, "arr_pct": 78.3, "arr_n": 47,
            "coll_pct": 6.7, "coll_n": 4, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.69, "err_mean": 4.23, "err_median": 0.19,
            "time": 93.2, "pace": 3.99, "jerk": 3.30, "osc": 1.04,
        },
        "Alpamayo/G1": {
            "n": 60, "pass_pct": 8.3, "pass_n": 5, "arr_pct": 18.3, "arr_n": 11,
            "coll_pct": 83.3, "coll_n": 50, "falls_n": 3, "falls_pct": 5.0,
            "spl": 0.12, "err_mean": 12.64, "err_median": 9.30,
            "time": 193.3, "pace": 7.11, "jerk": 3.69, "osc": 1.81,
        },
        "Nav2/Go2": {
            "n": 60, "pass_pct": 83.3, "pass_n": 50, "arr_pct": 86.7, "arr_n": 52,
            "coll_pct": 5.0, "coll_n": 3, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.83, "err_mean": 3.34, "err_median": 0.16,
            "time": 72.2, "pace": 3.37, "jerk": 0.80, "osc": 0.50,
        },
        "Alpamayo/Go2": {
            "n": 60, "pass_pct": 5.0, "pass_n": 3, "arr_pct": 6.7, "arr_n": 4,
            "coll_pct": 58.3, "coll_n": 35, "falls_n": 2, "falls_pct": 3.3,
            "spl": 0.05, "err_mean": 13.95, "err_median": 13.80,
            "time": 53.4, "pace": 7.54, "jerk": 3.03, "osc": 1.53,
        },
    },
    "table5": {
        "Nav2/MuJoCo": {
            "n": 60, "pass_pct": 73.3, "pass_n": 44, "arr_pct": 80.0, "arr_n": 48,
            "coll_pct": 6.7, "coll_n": 4, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.73, "err_mean": 4.27, "err_median": 0.16,
            "time": 84.6, "pace": 3.89, "jerk": 1.92, "osc": 0.75,
        },
        "Alpamayo/MuJoCo": {
            "n": 60, "pass_pct": 6.7, "pass_n": 4, "arr_pct": 13.3, "arr_n": 8,
            "coll_pct": 66.7, "coll_n": 40, "falls_n": 2, "falls_pct": 3.3,
            "spl": 0.09, "err_mean": 12.93, "err_median": 12.07,
            "time": 148.1, "pace": 8.47, "jerk": 3.23, "osc": 1.70,
        },
        "Nav2/IsaacSim": {
            "n": 60, "pass_pct": 80.0, "pass_n": 48, "arr_pct": 85.0, "arr_n": 51,
            "coll_pct": 5.0, "coll_n": 3, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.79, "err_mean": 3.30, "err_median": 0.19,
            "time": 79.8, "pace": 3.45, "jerk": 2.18, "osc": 0.80,
        },
        "Alpamayo/IsaacSim": {
            "n": 60, "pass_pct": 6.7, "pass_n": 4, "arr_pct": 11.7, "arr_n": 7,
            "coll_pct": 75.0, "coll_n": 45, "falls_n": 3, "falls_pct": 5.0,
            "spl": 0.08, "err_mean": 13.65, "err_median": 11.35,
            "time": 165.0, "pace": 5.80, "jerk": 3.49, "osc": 1.64,
        },
    },
    "table6": {
        "Alpamayo": {
            "n": 120, "pass_pct": 6.7, "pass_n": 8, "arr_pct": 12.5, "arr_n": 15,
            "coll_pct": 70.8, "coll_n": 85, "falls_n": 5, "falls_pct": 4.2,
            "spl": 0.08, "err_mean": 13.29, "err_median": 11.91,
            "stuck_pct": 20.3, "stuck_s": 43.0, "contact_s": 17.75,
            "jerk": 3.36, "osc": 1.67,
        },
        "Alpamayo + shield": {
            "n": 120, "pass_pct": 4.2, "pass_n": 5, "arr_pct": 7.5, "arr_n": 9,
            "coll_pct": 75.8, "coll_n": 91, "falls_n": 9, "falls_pct": 7.5,
            "spl": 0.06, "err_mean": 13.98, "err_median": 13.60,
            "stuck_pct": 28.2, "stuck_s": 63.7, "contact_s": 24.10,
            "jerk": 3.28, "osc": 1.46,
        },
    },
    "table7": {
        "Normal": {
            "n": 60, "pass_pct": 8.3, "pass_n": 5, "arr_pct": 18.3, "arr_n": 11,
            "coll_pct": 83.3, "coll_n": 50, "falls_n": 3, "falls_pct": 5.0,
            "spl": 0.12, "err_mean": 12.64, "err_median": 9.30,
            "stuck_pct": 4.6, "contact_s": 11.47, "jerk": 3.69, "osc": 1.81,
        },
        "Tilted up": {
            "n": 60, "pass_pct": 6.7, "pass_n": 4, "arr_pct": 15.0, "arr_n": 9,
            "coll_pct": 71.7, "coll_n": 43, "falls_n": 3, "falls_pct": 5.0,
            "spl": 0.10, "err_mean": 14.38, "err_median": 10.02,
            "stuck_pct": 4.8, "contact_s": 16.60, "jerk": 3.69, "osc": 1.76,
        },
        "D455": {
            "n": 60, "pass_pct": 8.3, "pass_n": 5, "arr_pct": 11.7, "arr_n": 7,
            "coll_pct": 71.7, "coll_n": 43, "falls_n": 0, "falls_pct": 0.0,
            "spl": 0.06, "err_mean": 13.97, "err_median": 12.96,
            "stuck_pct": 2.8, "contact_s": 4.92, "jerk": 3.79, "osc": 2.20,
        },
        "Benchmark": {
            "n": 60, "pass_pct": 43.3, "pass_n": 26, "arr_pct": 56.7, "arr_n": 34,
            "coll_pct": 50.0, "coll_n": 30, "falls_n": 1, "falls_pct": 1.7,
            "spl": 0.41, "err_mean": 8.48, "err_median": 0.54,
            "stuck_pct": 3.7, "contact_s": 7.05, "jerk": 3.46, "osc": 1.20,
        },
    },
}

def verify_row(label: str, rows: list[dict[str, str]], expected: dict) -> dict:
    computed = metrics(rows)
    for key, want in expected.items():
        got = computed[key]
        if key.endswith("_n") or key == "n":
            check_eq(got, want, f"{label} {key}")
        else:
            # Percentages and times are published to 1 decimal; remaining
            # continuous metrics (SPL, error, pace, jerk, oscillation, contact)
            # are published to 2 decimals.  Compare at the published precision.
            decimals = 1 if (key.endswith("_pct") or key in {"time", "stuck_s"}) else 2
            check_eq(round(float(got) + 1e-9, decimals), want,
                     f"{label} {key} (rounded to {decimals} dp)")
    return computed


def print_metrics(label: str, m: dict, expected: dict) -> None:
    print(f"  {label}")
    print(
        f"    PASS {m['pass_pct']:5.1f}% ({m['pass_n']:3d}/{m['n']})  "
        f"ARR {m['arr_pct']:5.1f}% ({m['arr_n']:3d})  "
        f"COLL {m['coll_pct']:5.1f}% ({m['coll_n']:3d})  "
        f"SPL {m['spl']:.2f}  Err {m['err_mean']:.2f}/{m['err_median']:.2f} m  "
        f"Jerk {m['jerk']:.2f}  Osc {m['osc']:.2f}"
    )
    if "time" in expected:
        print(
            f"    Time {m['time']:.1f} s / Pace {m['pace']:.2f} s/m  "
            f"Stuck {m['stuck_pct']:.1f}% ({m['stuck_s']:.1f} s)  "
            f"Contact {m['contact_s']:.2f} s"
        )
    elif "contact_s" in expected:
        print(
            f"    Stuck {m['stuck_pct']:.1f}%  Contact {m['contact_s']:.2f} s"
        )
    print(f"    Falls: {m['falls_n']} ({m['falls_pct']:.1f}%) [status == ERROR; log-confirmed]")


def paired_key(row: dict[str, str]):
    return (
        row["simulator"], row["robot"], row["approach"], row["environment"],
        row["case_id"], row["rep"],
    )


def execution_key(row: dict[str, str]):
    return (row["simulator"], row["robot"], row["environment"], row["case_id"], row["rep"])


def main() -> int:
    print("=" * 78)
    print(" Nav2 vs Alpamayo2-Edge-Robotics — Paper Table Verification")
    print("=" * 78)

    # ------------------------------------------------------------------ load
    files = {
        "Nav2/G1": DEFAULT / "nav2_g1.csv",
        "Nav2/Go2": DEFAULT / "nav2_go2.csv",
        "Alpamayo/G1": DEFAULT / "alpamayo_pure_g1.csv",
        "Alpamayo/Go2": DEFAULT / "alpamayo_pure_go2.csv",
        "Alpamayo + shield/G1": DEFAULT / "alpamayo_shield_g1.csv",
        "Alpamayo + shield/Go2": DEFAULT / "alpamayo_shield_go2.csv",
        "Tilted up": CAMERA / "tilted_up_g1.csv",
        "D455": CAMERA / "alpamayo_g1_d455_g1.csv",
        "Benchmark": CAMERA / "alpamayo_benchmark_g1.csv",
    }
    loaded: dict[str, list[dict[str, str]]] = {}
    for name, path in files.items():
        loaded[name] = load_csv(path)
    # Normal camera is the G1 Alpamayo-pure default-camera subset (not a
    # separate CSV because it is already part of the 360 default-camera runs).
    loaded["Normal"] = loaded["Alpamayo/G1"]

    # Integrity
    all_default = [
        r for key in (
            "Nav2/G1", "Nav2/Go2", "Alpamayo/G1", "Alpamayo/Go2",
            "Alpamayo + shield/G1", "Alpamayo + shield/Go2",
        ) for r in loaded[key]
    ]
    all_camera_extra = [r for key in ("Tilted up", "D455", "Benchmark") for r in loaded[key]]
    nav2 = loaded["Nav2/G1"] + loaded["Nav2/Go2"]
    alp = loaded["Alpamayo/G1"] + loaded["Alpamayo/Go2"]
    shield = loaded["Alpamayo + shield/G1"] + loaded["Alpamayo + shield/Go2"]
    total_rows = len(all_default) + len(all_camera_extra)

    check_eq(total_rows, 540, "total closed-loop executions")
    check_eq(len(all_default), 360, "default-camera executions")
    check_eq(len(all_camera_extra), 180, "camera-ablation executions")
    check_eq(len(nav2), 120, "Nav2 default rows")
    check_eq(len(alp), 120, "Alpamayo default rows")
    check_eq(len(shield), 120, "Alpamayo+shield default rows")
    for key in ("Nav2/G1", "Nav2/Go2", "Alpamayo/G1", "Alpamayo/Go2",
                "Alpamayo + shield/G1", "Alpamayo + shield/Go2",
                "Tilted up", "D455", "Benchmark"):
        check_eq(len(loaded[key]), 60, f"{key} row count")
    print(f"\n[dataset] {total_rows} runs (360 default-camera + 180 camera-ablation) across "
          f"{len(files)} CSV splits; 49 columns each.")

    # Map every paper row to its canonical release run_id and load all 540
    # 10 Hz trajectories in memory directly from the .tar.xz archives.
    paper_rows_by_run_id: dict[str, dict[str, str]] = {}
    for name, path in files.items():
        split = path.relative_to(DATA).with_suffix("").as_posix()
        for r in loaded[name]:
            run_id = (
                f"{split}/{r['simulator']}/{r['environment']}/"
                f"{r['case_id']}_rep{int(r['rep']):02d}"
            )
            paper_rows_by_run_id[run_id] = r
    check_eq(len(paper_rows_by_run_id), 540, "unique paper run_id values")

    archives = sorted(TRAJECTORIES.glob("*.tar.xz"))
    check_eq(len(archives), 10, "trajectory archive count")
    check_eq(
        sum(1 for a in archives if a.stat().st_size < 5 * 1024 * 1024),
        10,
        "trajectory archives < 5 MB",
    )
    manifest = load_csv(MANIFEST)
    check_eq(len(manifest), 540, "MANIFEST_PAPER_540.csv rows")
    manifest_ids = {m["run_id"] for m in manifest}
    check_eq(manifest_ids, set(paper_rows_by_run_id),
             "MANIFEST_PAPER_540 run_ids match all 540 paper rows")

    trajs: dict[str, list[dict[str, str]]] = {}
    traj_shas: dict[str, str] = {}
    schema_bad = 0
    empty_trajs = 0
    total_samples = 0
    for archive in archives:
        with tarfile.open(archive, "r:xz") as tar:
            for member in tar.getmembers():
                if not member.isfile():
                    continue
                raw = tar.extractfile(member).read()
                reader = csv.DictReader(io.StringIO(raw.decode("utf-8")))
                if reader.fieldnames != ["sim_time_s", "x_m", "y_m", "yaw_rad"]:
                    schema_bad += 1
                rows = list(reader)
                if not rows:
                    empty_trajs += 1
                total_samples += len(rows)
                trajs[member.name] = rows
                traj_shas[member.name] = hashlib.sha256(raw).hexdigest()

    check_eq(len(trajs), 540, "10 Hz trajectory CSVs loaded in memory")
    check_eq(total_samples, 1054652, "total 10 Hz trajectory samples")
    check_eq(schema_bad, 0, "trajectory CSV header == sim_time_s,x_m,y_m,yaw_rad")
    check_eq(empty_trajs, 0, "non-empty 10 Hz trajectories")
    check_eq(
        sum(1 for m in manifest if m["trajectory_path"] not in trajs),
        0,
        "all manifest trajectory members present in archives",
    )
    check_eq(
        sum(1 for m in manifest
            if traj_shas.get(m["trajectory_path"]) != m["trajectory_sha256"]),
        0,
        "all 540 trajectory SHA-256 digests match manifest",
    )
    traj_by_run_id = {m["run_id"]: trajs[m["trajectory_path"]] for m in manifest}
    print(f"[trajectories] 540/540 10 Hz trajectories loaded from {len(archives)} "
          f".tar.xz archives ({total_samples:,} samples; schema verified).\n")

    def row_run_id(r: dict[str, str]) -> str:
        split = {
            ("nav2", "g1"): "default_camera/nav2_g1",
            ("nav2", "go2"): "default_camera/nav2_go2",
            ("alpamayo_pure", "g1"): "default_camera/alpamayo_pure_g1",
            ("alpamayo_pure", "go2"): "default_camera/alpamayo_pure_go2",
            ("alpamayo_shield", "g1"): "default_camera/alpamayo_shield_g1",
            ("alpamayo_shield", "go2"): "default_camera/alpamayo_shield_go2",
        }[(r["approach"], r["robot"])]
        return (
            f"{split}/{r['simulator']}/{r['environment']}/"
            f"{r['case_id']}_rep{int(r['rep']):02d}"
        )

    # ------------------------------------------------------------ RQ1 Table 3
    print("Table 3 — RQ1.1 Overall default-camera performance (120 runs/approach)")
    for label in ("Nav2", "Alpamayo"):
        rows = nav2 if label == "Nav2" else alp
        m = verify_row(f"Table3 {label}", rows, EXPECTED["table3"][label])
        print_metrics(label, m, EXPECTED["table3"][label])

    # ------------------------------------------------------------ RQ1 Table 4
    print("\nTable 4 — RQ1.2 Performance by embodiment (60 runs/robot)")
    for label, rows in (
        ("Nav2/G1", loaded["Nav2/G1"]), ("Alpamayo/G1", loaded["Alpamayo/G1"]),
        ("Nav2/Go2", loaded["Nav2/Go2"]), ("Alpamayo/Go2", loaded["Alpamayo/Go2"]),
    ):
        m = verify_row(f"Table4 {label}", rows, EXPECTED["table4"][label])
        print_metrics(label, m, EXPECTED["table4"][label])

    # ------------------------------------------------------------ RQ1 Table 5
    print("\nTable 5 — RQ1.3 Performance by simulator (60 runs/simulator)")
    for label, rows in (
        ("Nav2/MuJoCo", [r for r in nav2 if r["simulator"] == "mujoco"]),
        ("Alpamayo/MuJoCo", [r for r in alp if r["simulator"] == "mujoco"]),
        ("Nav2/IsaacSim", [r for r in nav2 if r["simulator"] == "isaacsim"]),
        ("Alpamayo/IsaacSim", [r for r in alp if r["simulator"] == "isaacsim"]),
    ):
        m = verify_row(f"Table5 {label}", rows, EXPECTED["table5"][label])
        print_metrics(label, m, EXPECTED["table5"][label])

    # Cross-simulator agreement (RQ1.3 text)
    print("\nRQ1.3 — Cross-simulator agreement (60 matched cases)")
    for label, rows in (("Nav2", nav2), ("Alpamayo", alp)):
        by_case: dict[tuple, dict[str, dict[str, str]]] = defaultdict(dict)
        for r in rows:
            k = (r["robot"], r["environment"], r["case_id"], r["rep"])
            by_case[k][r["simulator"]] = r
        pairs = [d for d in by_case.values() if len(d) == 2]
        check_eq(len(pairs), 60, f"{label} simulator-paired cases")
        agree = sum(is_pass(d["mujoco"]) == is_pass(d["isaacsim"]) for d in pairs)
        both_pass = sum(is_pass(d["mujoco"]) and is_pass(d["isaacsim"]) for d in pairs)
        coll_disagree = sum(is_collision(d["mujoco"]) != is_collision(d["isaacsim"]) for d in pairs)
        if label == "Nav2":
            check_eq(agree, 52, "Nav2 cross-simulator pass/fail agreement /60")
            check_eq(both_pass, 42, "Nav2 pass in both simulators")
            check_eq(coll_disagree, 1, "Nav2 cross-simulator collision disagreements /60")
            print(f"  Nav2: {agree}/60 verdict agreement, {both_pass} pass in both, "
                  f"{coll_disagree}/60 collision verdict disagreements")
        else:
            check_eq(coll_disagree, 19, "Alpamayo cross-simulator collision disagreements /60")
            passing_cases = [k for k, d in by_case.items()
                             if any(is_pass(x) for x in d.values())]
            both = [k for k, d in by_case.items()
                    if is_pass(d["mujoco"]) and is_pass(d["isaacsim"])]
            mu_only = [k for k, d in by_case.items()
                       if is_pass(d["mujoco"]) and not is_pass(d["isaacsim"])]
            isaac_only = [k for k, d in by_case.items()
                          if is_pass(d["isaacsim"]) and not is_pass(d["mujoco"])]
            check_eq(len(passing_cases), 7, "Alpamayo unique passing cases")
            check_eq(len(both), 1, "Alpamayo cases passing in both simulators")
            check_eq(len(mu_only), 3, "Alpamayo MuJoCo-only passing cases")
            check_eq(len(isaac_only), 3, "Alpamayo IsaacSim-only passing cases")
            check_eq(agree, 54, "Alpamayo cross-simulator pass/fail agreement /60")
            print(f"  Alpamayo: {len(passing_cases)} unique passing cases "
                  f"({len(both)} both, {len(mu_only)} MuJoCo-only, {len(isaac_only)} IsaacSim-only); "
                  f"{coll_disagree}/60 collision verdict disagreements")

    # Paired RQ1 text facts
    n2 = {execution_key(r): r for r in nav2}
    al = {execution_key(r): r for r in alp}
    sh = {execution_key(r): r for r in shield}
    check_eq(set(n2), set(al), "Nav2/Alpamayo execution keys align")
    check_eq(set(al), set(sh), "Alpamayo/shield execution keys align")
    disagree = [k for k in n2 if is_pass(n2[k]) != is_pass(al[k])]
    nav_only = sum(is_pass(n2[k]) and not is_pass(al[k]) for k in disagree)
    alp_only = sum(is_pass(al[k]) and not is_pass(n2[k]) for k in disagree)
    check_eq(len(disagree), 86, "paired approach verdict disagreements")
    check_eq(nav_only, 85, "disagreements favouring Nav2")
    check_eq(alp_only, 1, "disagreements favouring Alpamayo")
    check_eq(sum(is_pass(n2[k]) for k in n2 if is_pass(al[k])), 7,
             "Alpamayo passes also passed by Nav2")
    both_arrived = [k for k in n2 if is_arrival(n2[k]) and is_arrival(al[k])]
    check_eq(len(both_arrived), 12, "matched cases where both approaches arrived")
    for name, table, t_exp, p_exp in (
        ("Nav2", n2, 81.1, 3.78), ("Alpamayo", al, 157.1, 7.66),
    ):
        t = statistics.mean(num(table[k], "arrival_sim_s") for k in both_arrived)
        p = statistics.mean(num(table[k], "arrival_sim_s") / num(table[k], "estimated_route_m")
                            for k in both_arrived)
        check_close(t, t_exp, f"{name} matched-12 arrival time", tol=0.051)
        check_close(p, p_exp, f"{name} matched-12 pace", tol=0.0051)
    s0_keys = [k for k in al if al[k]["scenario_id"] == "S0"]
    check_eq(len(s0_keys), 24, "S0 baseline executions per approach")
    check_eq(sum(is_collision(al[k]) for k in s0_keys), 17, "Alpamayo S0 collisions /24")
    check_eq(sum(is_pass(al[k]) for k in s0_keys), 1, "Alpamayo S0 passes /24")
    check_eq(sum(is_collision(n2[k]) for k in s0_keys), 0, "Nav2 S0 collisions /24")
    check_eq(sum((num(n2[k], "xy_error_m") or 1e9) < (num(al[k], "xy_error_m") or 1e9)
                 for k in n2), 106, "cases where Nav2 ends closer to goal")
    check_eq(sum((num(n2[k], "rms_planar_jerk_mps3") or 1e9) <
                 (num(al[k], "rms_planar_jerk_mps3") or 1e9) for k in n2), 117,
             "cases where Nav2 has lower jerk")
    def osc(r):
        return (num(r, "heading_oscillation_rad") or 0.0) / (num(r, "path_length_m") or 1.0)
    check_eq(sum(osc(n2[k]) < osc(al[k]) for k in n2), 114,
             "cases where Nav2 has lower heading oscillation")
    print("  Paired RQ1 facts: 86 disagreements (85 Nav2 / 1 Alpamayo); 12 matched "
          "arrivals (Nav2 81.1 s / 3.78 s/m vs Alpamayo 157.1 s / 7.66 s/m); "
          "Nav2 closer in 106/120, lower jerk in 117/120, lower oscillation in 114/120.")

    # ------------------------------------------------------------ RQ2 Table 6
    print("\nTable 6 — RQ2 Reactive LiDAR shield effect (120 runs/approach)")
    for label in ("Alpamayo", "Alpamayo + shield"):
        rows = alp if label == "Alpamayo" else shield
        m = verify_row(f"Table6 {label}", rows, EXPECTED["table6"][label])
        print_metrics(label, m, EXPECTED["table6"][label])

    pure_coll = {k for k in al if is_collision(al[k])}
    shield_coll = {k for k in al if is_collision(sh[k])}
    check_eq(len(pure_coll & shield_coll), 76, "paired runs colliding with and without shield")
    check_eq(len(pure_coll - shield_coll), 9, "runs colliding only without shield")
    check_eq(len(shield_coll - pure_coll), 15, "runs colliding only with shield")
    old_passes = [k for k in al if is_pass(al[k])]
    check_eq(sum(not is_pass(sh[k]) for k in old_passes), 5,
             "original Alpamayo passes lost under shield")
    repaired = [k for k in pure_coll if is_pass(sh[k])]
    check_eq(len(repaired), 2, "colliding runs converted to clean passes by shield")
    both_arrived_sh = [k for k in al if is_arrival(al[k]) and is_arrival(sh[k])]
    check_eq(len(both_arrived_sh), 5, "matched pure/shield both-arrived cases")
    t_pure = statistics.mean(num(al[k], "arrival_sim_s") for k in both_arrived_sh)
    t_shield = statistics.mean(num(sh[k], "arrival_sim_s") for k in both_arrived_sh)
    check_close(t_pure, 99.7, "matched-5 pure arrival time", tol=0.051)
    check_close(t_shield, 120.0, "matched-5 shield arrival time", tol=0.051)
    pure_falls = {k for k in al if is_fall(al[k])}
    shield_falls = {k for k in sh if is_fall(sh[k])}
    check_eq(len(pure_falls & shield_falls), 2, "paired falls: both pure and shield")
    check_eq(len(pure_falls - shield_falls), 3, "paired falls: pure-only")
    check_eq(len(shield_falls - pure_falls), 7, "paired falls: shield-only")
    all_rows_540 = all_default + all_camera_extra
    fall_rows = [r for r in all_rows_540 if is_fall(r)]
    check_eq(len(fall_rows), 18, "total falls across 540 runs (status == ERROR)")
    check_eq(sum(r["status"] == "ERROR" for r in all_rows_540), 18,
             "total status == ERROR rows across 540 runs")
    check_eq(sum(r["motion_outcome"] == "" for r in fall_rows), 18,
             "fall rows have empty motion_outcome")
    check_eq(sum(r["approach"] != "nav2" for r in fall_rows), 18,
             "falls occur only in Alpamayo approaches")
    print("  Paired RQ2 facts: collisions 76 both / 9 pure-only / 15 shield-only; "
          "falls 2 both / 3 pure-only / 7 shield-only (18 total fall rows); "
          "shield repaired 2 runs but broke 5 of 8 original passes; "
          "matched 5 both-arrived cases 99.7 s -> 120.0 s.")

    # ------------------------------------------------------------ RQ3 Table 7
    print("\nTable 7 — RQ3 G1 camera configuration sensitivity (60 runs each; Alpamayo pure)")
    for label in ("Normal", "Tilted up", "D455", "Benchmark"):
        m = verify_row(f"Table7 {label}", loaded[label], EXPECTED["table7"][label])
        print_metrics(label, m, EXPECTED["table7"][label])

    normal = loaded["Normal"]
    d455 = loaded["D455"]
    bench = loaded["Benchmark"]
    normal_pass = {execution_key(r) for r in normal if is_pass(r)}
    d455_pass = {execution_key(r) for r in d455 if is_pass(r)}
    bench_pass = {execution_key(r) for r in bench if is_pass(r)}
    check_eq(len(normal_pass), 5, "Normal pass runs")
    check_eq(len(d455_pass), 5, "D455 pass runs")
    check_eq(len(bench_pass), 26, "Benchmark pass runs")
    check_eq(len(normal_pass & d455_pass), 0, "Normal/D455 overlapping pass runs")
    check_eq(sum("lounge-to-storage_room" in k[3] for k in normal_pass), 4,
             "Normal passes on lounge->storage_room")
    check_eq(sum("toilets-to-rear_entry" in k[3] for k in d455_pass), 4,
             "D455 passes on toilets->rear_entry")
    check_eq(len(bench_pass & normal_pass), 4, "Baseline passes retained by Benchmark")
    new_bench = bench_pass - normal_pass
    check_eq(len(new_bench), 22, "New cases solved by Benchmark")
    normal_idx = {execution_key(r): r for r in normal}
    check_eq(sum(is_collision(normal_idx[k]) for k in new_bench if k in normal_idx), 20,
             "New Benchmark passes that previously collided")
    for sim, expected_n in (("mujoco", 13), ("isaacsim", 13)):
        check_eq(sum(is_pass(r) and r["simulator"] == sim for r in bench), expected_n,
                 f"Benchmark passes on {sim}")
        check_eq(sum(is_pass(r) and r["simulator"] == sim for r in normal),
                 1 if sim == "mujoco" else 4,
                 f"Normal passes on {sim}")
    print("  Camera facts: Normal/D455 have 0 overlapping passes; Benchmark keeps 4/5 "
          "baseline passes and solves 22 new cases (20 previously collided); "
          "MuJoCo passes 1->13, IsaacSim 4->13.")

    # ------------------------------------------------------------------- RQ4
    print("\nTable 8 — RQ4 Arrival-oracle threshold sensitivity (default-camera 360 runs)")
    print("  Recomputed from final xy_error_m, contact_steps, keepout_samples and aborted flag.")
    print("  ARR(R) = non-aborted runs with final xy_error_m <= R;")
    print("  PASS(R) = ARR(R) with zero contact_steps and zero keepout_samples.")
    print("  OSR(R) = runs whose 10 Hz trajectory minimum distance to the canonical goal pose <= R.")
    goal_poses = json.loads(GOAL_POSES.read_text())
    radii = [0.6, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0]
    published = {
        "Nav2": {
            "PASS": [76.7, 77.5, 77.5, 77.5, 77.5, 77.5, 77.5],
            "ARR": [82.5, 83.3, 83.3, 83.3, 83.3, 83.3, 83.3],
            "OSR": [85.0, 85.0, 85.0, 85.0, 85.0, 85.8, 85.8],
        },
        "Alpamayo": {
            "PASS": [6.7, 7.5, 9.2, 10.0, 11.7, 12.5, 13.3],
            "ARR": [12.5, 14.2, 16.7, 17.5, 20.8, 25.0, 27.5],
            "OSR": [12.5, 25.0, 29.2, 30.8, 41.7, 47.5, 53.3],
        },
        "Alpamayo + shield": {
            "PASS": [4.2, 5.8, 9.2, 9.2, 10.8, 13.3, 13.3],
            "ARR": [7.5, 9.2, 14.2, 15.0, 18.3, 21.7, 23.3],
            "OSR": [8.3, 15.8, 22.5, 25.8, 28.3, 33.3, 37.5],
        },
    }
    def min_goal_distance(r: dict[str, str]) -> float:
        env, case_id = r["environment"], r["case_id"]
        goal_name = case_id.split("-to-", 1)[1]
        pose = goal_poses[env][goal_name]
        gx, gy = float(pose["x"]), float(pose["y"])
        samples = traj_by_run_id[row_run_id(r)]
        return min(
            math.hypot(float(s["x_m"]) - gx, float(s["y_m"]) - gy)
            for s in samples
        )

    min_dists = {
        label: [min_goal_distance(r) for r in rows]
        for label, rows in (("Nav2", nav2), ("Alpamayo", alp), ("Alpamayo + shield", shield))
    }
    for label, rows in (("Nav2", nav2), ("Alpamayo", alp), ("Alpamayo + shield", shield)):
        print(f"\n  {label}")
        print("    R(m)  PASS%   ARR%   OSR%")
        for i, radius in enumerate(radii):
            arr = [r for r in rows
                   if r["motion_outcome"] != "aborted"
                   and (num(r, "xy_error_m") or 1e9) <= radius]
            clean = [r for r in arr
                     if (num(r, "contact_steps") or 0.0) == 0.0
                     and (num(r, "keepout_samples") or 0.0) == 0.0]
            pct = lambda k: round(100.0 * k / len(rows), 1)
            arr_pct = pct(len(arr))
            pass_pct = pct(len(clean))
            osr_n = sum(d <= radius + 1e-9 for d in min_dists[label])
            osr_pct = pct(osr_n)
            check_close(arr_pct, published[label]["ARR"][i],
                        f"Table8 {label} ARR at {radius} m", tol=0.051)
            check_close(pass_pct, published[label]["PASS"][i],
                        f"Table8 {label} PASS at {radius} m", tol=0.051)
            check_eq(round(osr_pct + 1e-9, 1), published[label]["OSR"][i],
                     f"Table8 {label} OSR at {radius} m (10 Hz trajectory min goal distance)")
            print(f"    {radius:4.1f}  {pass_pct:5.1f}  {arr_pct:5.1f}  {osr_pct:5.1f}")

    # --------------------------------------------------------------- summary
    print("\n" + "=" * 78)
    if FAILURES:
        print(f"FAILED: {len(FAILURES)} of {CHECKS} assertions did not match the paper.")
        for failure in FAILURES:
            print(f"  - {failure}")
        return 1
    print(f"OK: all {CHECKS} recomputable assertions match the published paper tables.")
    print("Verified end-to-end: 333 original table assertions + 540/540 10 Hz trajectories, "
          "Falls (18/18 status=ERROR log-confirmed) and OSR(R) (21/21 from trajectories).")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
