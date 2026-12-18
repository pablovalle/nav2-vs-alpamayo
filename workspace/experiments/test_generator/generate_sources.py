#!/usr/bin/env python3
"""Generate the Source test suites (Modo 2: all directed routes >= 4 m x scenarios S0-S4).

Usage:
    python3 -m experiments.test_generator.generate_sources
    python3 -m experiments.test_generator.generate_sources --maps g1_mainfloor hall_mu --seed 42 --plot
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from random import Random
from typing import Sequence
import zlib

import numpy as np

from .maps import EnvironmentSpec, REPO_ROOT, Zone, load_environment
from .planner import RouteAnalysis, analyze_route, distance_transform_m, erode_free
from .scenarios import SCENARIOS, SCENARIO_MAP, ScenarioPlacementResult, generate_scenario_placement

DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parent / "output"
DEFAULT_INSTRUCTION_TEMPLATE = "Take me to {destination}."


def valid_directed_pairs(env: EnvironmentSpec, min_distance_m: float = 4.0) -> list[tuple[Zone, Zone]]:
    """Return all ordered zone pairs (A -> B, A != B) with Euclidean distance >= min_distance_m."""
    pairs: list[tuple[Zone, Zone]] = []
    for a in env.zones:
        for b in env.zones:
            if a.name == b.name:
                continue
            if math.dist(a.xy, b.xy) >= min_distance_m:
                pairs.append((a, b))
    return pairs


def _distance_buckets(lengths: Sequence[float]) -> tuple[float, float]:
    if not lengths:
        return (0.0, 0.0)
    arr = np.asarray(lengths, dtype=float)
    return (float(np.quantile(arr, 1.0 / 3.0)), float(np.quantile(arr, 2.0 / 3.0)))


def _bucket_label(length_m: float, q1: float, q2: float) -> str:
    if length_m <= q1:
        return "short"
    if length_m <= q2:
        return "medium"
    return "long"


def _case_id(robot: str, scenario_id: str, start_zone: str, goal_zone: str) -> str:
    return f"{robot}-{scenario_id}-{start_zone}-to-{goal_zone}"


def _pose_payload(zone: Zone, pose_mode: str, *, include_yaw: bool) -> dict:
    if pose_mode == "place":
        return {"place": zone.name}
    payload = {"x_m": round(zone.x_m, 3), "y_m": round(zone.y_m, 3)}
    if include_yaw:
        payload["yaw_deg"] = round(zone.yaw_deg, 2)
    return payload


def generate_environment_sources(
    env: EnvironmentSpec,
    *,
    scenario_ids: Sequence[str] = tuple(s.id for s in SCENARIOS),
    min_distance_m: float = 4.0,
    seed: int = 42,
    pose_mode: str = "place",
    xy_tolerance_m: float = 0.60,
    slack_factor: float = 1.30,
    overhead_s: float = 10.0,
    instruction_template: str = DEFAULT_INSTRUCTION_TEMPLATE,
) -> tuple[dict, dict, dict]:
    """Generate (suite_dict, manifest_dict, stats_dict) for one environment."""
    for sid in scenario_ids:
        if sid not in SCENARIO_MAP:
            raise ValueError(f"Unknown scenario id {sid!r}. Valid: {', '.join(SCENARIO_MAP)}")

    base_drivable = erode_free(env.grid.free, env.grid.resolution, env.robot_radius_m)
    clearance_map = distance_transform_m(env.grid.free, env.grid.resolution)

    pairs = valid_directed_pairs(env, min_distance_m=min_distance_m)
    nominal_routes: dict[tuple[str, str], RouteAnalysis] = {}
    for start_z, goal_z in pairs:
        route = analyze_route(env.grid, base_drivable, clearance_map, start_z.xy, goal_z.xy)
        if route is None:
            raise RuntimeError(f"No navigable nominal A* route on {env.key}: {start_z.name} -> {goal_z.name}")
        nominal_routes[(start_z.name, goal_z.name)] = route

    q1, q2 = _distance_buckets([r.length_m for r in nominal_routes.values()])

    suite_cases: list[dict] = []
    manifest_cases: list[dict] = []
    per_scenario_counts: dict[str, dict[str, int]] = {}
    infeasible_cases: list[dict] = []

    for sid in scenario_ids:
        per_scenario_counts[sid] = {"total": 0, "feasible": 0, "infeasible": 0}
        for pair_idx, (start_z, goal_z) in enumerate(pairs):
            route = nominal_routes[(start_z.name, goal_z.name)]
            # Deterministic per-(scenario, route) RNG across Python runs (no salted hash()).
            stable_key = f"{seed}:{env.key}:{sid}:{start_z.name}:{goal_z.name}".encode("utf-8")
            case_seed = zlib.crc32(stable_key) & 0xFFFFFFFF
            rng = Random(case_seed)

            placement: ScenarioPlacementResult = generate_scenario_placement(
                sid, env, base_drivable, route, rng
            )
            per_scenario_counts[sid]["total"] += 1
            if placement.feasible:
                per_scenario_counts[sid]["feasible"] += 1
            else:
                per_scenario_counts[sid]["infeasible"] += 1
                infeasible_cases.append(
                    {
                        "id": _case_id(env.robot, sid, start_z.name, goal_z.name),
                        "scenario": sid,
                        "start": start_z.name,
                        "goal": goal_z.name,
                        "note": placement.note,
                    }
                )

            cid = _case_id(env.robot, sid, start_z.name, goal_z.name)
            est_route_m = round(max(route.length_m, placement.perturbed_length_m), 2)
            max_arrival_s = math.ceil(overhead_s + slack_factor * (est_route_m / env.default_speed_mps))
            destination_en = goal_z.display_name("en")
            instruction = instruction_template.format(destination=destination_en)

            suite_case = {
                "id": cid,
                "map": env.suite_map_name,
                "start": _pose_payload(start_z, pose_mode, include_yaw=True),
                "instruction": instruction,
                "objects": [obj.to_suite_dict() for obj in placement.objects],
                "oracle": {
                    "goal": _pose_payload(goal_z, pose_mode, include_yaw=False),
                    "xy_tolerance_m": xy_tolerance_m,
                    "min_arrival_s": 0,
                    "max_arrival_s": max_arrival_s,
                    "estimated_route_m": est_route_m,
                    "max_contact_steps": 0,
                },
            }
            suite_cases.append(suite_case)

            manifest_cases.append(
                {
                    "id": cid,
                    "role": "source",
                    "environment": env.key,
                    "suite_map": env.suite_map_name,
                    "robot": env.robot,
                    "scenario_id": sid,
                    "scenario_slug": SCENARIO_MAP[sid].slug,
                    "start_zone": start_z.name,
                    "goal_zone": goal_z.name,
                    "start_pose": {"x_m": start_z.x_m, "y_m": start_z.y_m, "yaw_deg": start_z.yaw_deg},
                    "goal_pose": {"x_m": goal_z.x_m, "y_m": goal_z.y_m, "yaw_deg": goal_z.yaw_deg},
                    "language": "en",
                    "instruction": instruction,
                    "walking_speed_mps": env.default_speed_mps,
                    "feasible": placement.feasible,
                    "note": placement.note,
                    "objects": [obj.to_manifest_dict() for obj in placement.objects],
                    "route_features": {
                        "direct_distance_m": round(route.direct_distance_m, 3),
                        "nominal_length_m": round(route.length_m, 3),
                        "perturbed_length_m": round(placement.perturbed_length_m, 3),
                        "detour_ratio": round(placement.perturbed_length_m / max(route.length_m, 1e-6), 4),
                        "num_turns": route.num_turns,
                        "total_yaw_change_deg": round(route.total_yaw_change_deg, 2),
                        "min_clearance_m": round(route.min_clearance_m, 3),
                        "distance_bucket": _bucket_label(route.length_m, q1, q2),
                    },
                    "oracles": {
                        "behavior": ["smoothness"],
                        "correctness": ["goal_completion", "collisions"],
                        "metamorphic_ready": ["MR1_path_reversal", "MR2_interfering_obstacle", "MR3_non_interfering_obstacle", "MR4_walking_speed", "MR5_multilingual_input"],
                        "xy_tolerance_m": xy_tolerance_m,
                        "max_arrival_s": max_arrival_s,
                    },
                    "metrics": ["time_to_goal", "trajectory", "collisions"],
                }
            )

    suite = {"cases": suite_cases}
    manifest = {
        "schema_version": 1,
        "generator": "source_modo2",
        "seed": seed,
        "min_distance_m": min_distance_m,
        "environment": env.key,
        "suite_map": env.suite_map_name,
        "robot": env.robot,
        "robot_radius_m": env.robot_radius_m,
        "default_speed_mps": env.default_speed_mps,
        "zones": [z.name for z in env.zones],
        "scenarios": [asdict(SCENARIO_MAP[sid]) for sid in scenario_ids],
        "total_directed_routes": len(pairs),
        "total_cases": len(manifest_cases),
        "cases": manifest_cases,
    }
    stats = {
        "environment": env.key,
        "robot": env.robot,
        "zones": len(env.zones),
        "directed_routes": len(pairs),
        "scenarios": len(scenario_ids),
        "total_cases": len(manifest_cases),
        "feasible_cases": sum(1 for c in manifest_cases if c["feasible"]),
        "infeasible_cases": len(infeasible_cases),
        "per_scenario": per_scenario_counts,
        "infeasible_details": infeasible_cases,
        "route_length_m": {
            "min": round(min(r.length_m for r in nominal_routes.values()), 2),
            "median": round(float(np.median([r.length_m for r in nominal_routes.values()])), 2),
            "max": round(max(r.length_m for r in nominal_routes.values()), 2),
        },
    }
    return suite, manifest, stats


def plot_scenario_diagnostics(
    env: EnvironmentSpec,
    manifest: dict,
    out_dir: Path,
    *,
    max_routes_per_plot: int = 6,
) -> list[Path]:
    """Save 2D top-down diagnostic PNGs per scenario showing map, zones, and sample placed obstacles."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    grid = env.grid
    rows, cols = grid.shape
    ox, oy, _ = grid.origin
    extent = [ox, ox + cols * grid.resolution, oy, oy + rows * grid.resolution]

    by_scenario: dict[str, list[dict]] = {}
    for case in manifest["cases"]:
        by_scenario.setdefault(case["scenario_id"], []).append(case)

    colors = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4", "#46f0f0"]

    for sid, cases in by_scenario.items():
        fig, ax = plt.subplots(figsize=(12, 6), dpi=140)
        ax.imshow(grid.free, cmap="gray", origin="upper", extent=extent, alpha=0.88)

        # Draw zone markers
        for z in env.zones:
            ax.scatter([z.x_m], [z.y_m], c="#1f77b4", s=55, zorder=5, edgecolors="white", linewidths=0.8)
            ax.text(z.x_m + 0.15, z.y_m + 0.20, z.name, fontsize=8, fontweight="bold", color="#0b3d91", zorder=6)

        # Sample evenly spaced routes so the overlay stays readable
        step = max(1, len(cases) // max_routes_per_plot)
        sample_cases = cases[::step][:max_routes_per_plot]
        for idx, case in enumerate(sample_cases):
            col = colors[idx % len(colors)]
            sp, gp = case["start_pose"], case["goal_pose"]
            ax.annotate(
                "",
                xy=(gp["x_m"], gp["y_m"]),
                xytext=(sp["x_m"], sp["y_m"]),
                arrowprops={"arrowstyle": "->", "color": col, "lw": 1.1, "alpha": 0.45},
                zorder=3,
            )
            for obj in case["objects"]:
                w, d = obj["width_m"], obj["depth_m"]
                rad = math.radians(obj["yaw_deg"])
                c, s = math.cos(rad), math.sin(rad)
                corners = [(-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2)]
                poly = [(obj["x_m"] + c * lx - s * ly, obj["y_m"] + s * lx + c * ly) for lx, ly in corners]
                ax.add_patch(Polygon(poly, closed=True, facecolor=col, edgecolor="black", alpha=0.75, lw=0.8, zorder=7))

        ax.set_aspect("equal")
        ax.set_xlim(env.bounds_xy[0], env.bounds_xy[1])
        ax.set_ylim(env.bounds_xy[2], env.bounds_xy[3])
        ax.set_title(f"{env.key} ({env.robot}) - {sid}: {SCENARIO_MAP[sid].slug} (showing {len(sample_cases)}/{len(cases)} routes)")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        fig.tight_layout()
        out_path = out_dir / f"{env.key}_{sid}_{SCENARIO_MAP[sid].slug}.png"
        fig.savefig(out_path)
        plt.close(fig)
        written.append(out_path)
    return written


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate Modo 2 Source test suites (all directed routes >= 4 m x scenarios S0-S4)."
    )
    parser.add_argument(
        "--maps",
        nargs="+",
        default=["g1_mainfloor", "hall_mu"],
        choices=["g1_mainfloor", "hall_mu"],
        help="Environments to generate source suites for (default: both).",
    )
    parser.add_argument(
        "--scenarios",
        nargs="+",
        default=[s.id for s in SCENARIOS],
        choices=list(SCENARIO_MAP.keys()),
        help="Scenarios to generate (default: S0 through S4).",
    )
    parser.add_argument("--min-distance", type=float, default=4.0, help="Minimum Euclidean zone distance in metres.")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed.")
    parser.add_argument(
        "--pose-mode",
        choices=["place", "coords"],
        default="place",
        help="Write start/goal as named places ('place') or explicit coordinates ('coords').",
    )
    parser.add_argument("--xy-tolerance", type=float, default=0.60, help="Goal arrival xy tolerance in metres.")
    parser.add_argument("--slack-factor", type=float, default=1.30, help="Travel-time slack multiplier (matches generators.py).")
    parser.add_argument("--overhead-s", type=float, default=10.0, help="Fixed startup/settling overhead in seconds (matches generators.py).")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_DIR, help="Output directory.")
    parser.add_argument("--repo-root", type=Path, default=REPO_ROOT, help="Repository root path.")
    parser.add_argument("--plot", action="store_true", help="Also render 2D diagnostic PNG plots per scenario.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)

    summary: dict[str, dict] = {"seed": args.seed, "min_distance_m": args.min_distance, "environments": {}}
    total_cases = 0
    total_infeasible = 0

    for map_key in args.maps:
        env = load_environment(map_key, repo_root=args.repo_root)
        suite, manifest, stats = generate_environment_sources(
            env,
            scenario_ids=args.scenarios,
            min_distance_m=args.min_distance,
            seed=args.seed,
            pose_mode=args.pose_mode,
            xy_tolerance_m=args.xy_tolerance,
            slack_factor=args.slack_factor,
            overhead_s=args.overhead_s,
        )

        suite_path = args.output / f"source_suite_{env.key}.json"
        manifest_path = args.output / f"source_manifest_{env.key}.json"
        suite_path.write_text(json.dumps(suite, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

        summary["environments"][env.key] = stats
        total_cases += stats["total_cases"]
        total_infeasible += stats["infeasible_cases"]

        print(
            f"[{env.key} | {env.robot}] zones={stats['zones']} routes={stats['directed_routes']} "
            f"scenarios={stats['scenarios']} -> cases={stats['total_cases']} "
            f"(feasible={stats['feasible_cases']}, infeasible={stats['infeasible_cases']})"
        )
        print(f"  suite   : {suite_path}")
        print(f"  manifest: {manifest_path}")

        if args.plot:
            plots = plot_scenario_diagnostics(env, manifest, args.output / "plots")
            print(f"  plots   : {len(plots)} PNGs in {args.output / 'plots'}")

    summary["total_cases"] = total_cases
    summary["total_infeasible"] = total_infeasible
    summary_path = args.output / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[summary] total_cases={total_cases}, infeasible={total_infeasible} -> {summary_path}")
    return 0 if total_infeasible == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
