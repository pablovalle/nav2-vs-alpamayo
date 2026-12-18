"""Build matched Isaac Sim suites and validate conservative 2D route geometry."""

import argparse
from collections import defaultdict
from dataclasses import replace
import json
import math
from pathlib import Path
from random import Random

import yaml

from experiments.nondeterminism_pilot.build_pilot_suite import (
    ENVIRONMENTS, REPO, SCENARIOS, SOURCE, _write_hall_overrides,
)
from experiments.nondeterminism_pilot.run_pilot import _atomic_json
from experiments.test_generator.maps import _load_ros_occupancy, load_g1_mainfloor, load_hall_mu
from experiments.test_generator.planner import (
    PlacedObject, _nearest_free_cell, analyze_route, distance_transform_m, erode_free, verify_objects_on_route,
)
from experiments.test_generator.scenarios import generate_scenario_placement

HERE = Path(__file__).resolve().parent
SUITES = HERE / "suites"
ROBOT_RADII = {"g1": 0.34, "go2": 0.36}
APPROACHES = {"nav2": ("nav2", True), "alpamayo_pure": ("alpamayo", False),
              "alpamayo_shield": ("alpamayo", True)}
EXPECTED_ROUTES = {"g1_mainfloor": 28, "hall_mu": 42}
PILOT_MAX_ARRIVAL_S = 300.0
PILOT_ROUTES = {
    "g1_mainfloor": {
        ("vending_machines", "storage_room"): "short",
        ("lounge", "storage_room"): "medium",
        ("vending_machines", "entrance"): "long",
    },
    "hall_mu": {
        ("bleachers", "reception"): "short",
        ("toilets", "rear_entry"): "medium",
        ("vending_machines", "reception"): "long",
    },
}
CONSERVATIVE_RADIUS = max(ROBOT_RADII.values())
MAIN_FLOOR_CATALOG = REPO / "src/rcpt_bringup/maps/g1_mainfloor.yaml"


def _pose(meta, name):
    return tuple(meta[name][axis] for axis in ("x_m", "y_m"))


def _objects(entries):
    return [PlacedObject(sim_type=obj["type"], **{key: value for key, value in obj.items() if key != "type"})
            for obj in entries]


def shared_hall_map():
    """Both launchers use SLAM grids with the same cells and map frame."""
    isaac = REPO / "receptionist_IsaacSim/hall_mu/navigation/map.yaml"
    mujoco = REPO / "environments/hall_mu/navigation/map.yaml"
    isaac_spec = yaml.safe_load(isaac.read_text())
    mujoco_spec = yaml.safe_load(mujoco.read_text())
    isaac_image = isaac.with_name(isaac_spec.pop("image"))
    mujoco_image = mujoco.with_name(mujoco_spec.pop("image"))
    if isaac_spec != mujoco_spec or isaac_image.read_bytes() != mujoco_image.read_bytes():
        raise ValueError("the Hall SLAM occupancy grids differ between MuJoCo and Isaac Sim")
    return isaac


def _environment(name):
    if name == "hall_mu":
        map_yaml = shared_hall_map()
        env = load_hall_mu(grid=_load_ros_occupancy(map_yaml, target_res=0.05))
        return env, map_yaml
    map_yaml = REPO / "src/rcpt_bringup/maps/g1_mainfloor/map.yaml"
    return replace(load_g1_mainfloor(), grid=_load_ros_occupancy(map_yaml, target_res=0.05),
                   robot_radius_m=CONSERVATIVE_RADIUS), map_yaml


def _resolved_poses(env, drivable, routes, yaws):
    # Move a named endpoint only when the surveyed pose has no conservative
    # footprint clearance. The same catalogue pose is used as start and goal.
    resolved = {}
    grid = env.grid
    for variants in routes.values():
        nominal = variants["S0"]
        for endpoint in ("start", "goal"):
            zone = nominal[f"{endpoint}_zone"]
            data = dict(nominal[f"{endpoint}_pose"], yaw_deg=yaws[zone])
            if zone in resolved:
                continue
            xy = _pose(nominal, f"{endpoint}_pose")
            if grid.is_free_xy(xy, drivable):
                resolved[zone] = data
                continue
            cell = _nearest_free_cell(drivable, *grid.cell(xy), max_radius=6)
            if cell is None or not grid.is_free_xy(xy):
                raise ValueError(f"{env.key}: no valid conservative pose near {zone}")
            x, y = grid.xy(cell[1], cell[0])
            resolved[zone] = dict(data, x_m=round(float(x), 6), y_m=round(float(y), 6))
    return resolved


def _validated_cases(env, routes, seed, suite_cases, maximum, yaws):
    radius = CONSERVATIVE_RADIUS
    grid = env.grid
    drivable = erode_free(grid.free, grid.resolution, radius)
    clearance = distance_transform_m(grid.free, grid.resolution)
    poses = _resolved_poses(env, drivable, routes, yaws)
    for route_id, variants in sorted(routes.items()):
        start_pose, goal_pose = (poses[name] for name in route_id)
        start, goal = (tuple(pose[axis] for axis in ("x_m", "y_m")) for pose in (start_pose, goal_pose))
        if math.dist(start, goal) < 4:
            raise ValueError(f"{env.key} {route_id}: resolved poses are less than 4 m apart")
        route = analyze_route(grid, drivable, clearance, start, goal)
        if route is None:
            raise ValueError(f"{env.key} {route_id}: no nominal path at radius {radius} m")
        for scenario in SCENARIOS:
            meta = variants[scenario]
            source_case = suite_cases[meta["id"]]
            objects = _objects(meta["objects"])
            valid, _, perturbed = verify_objects_on_route(
                grid, drivable, objects, start, goal, radius, min_pass_margin_m=0.08)
            adjusted = not valid
            if adjusted:
                for attempt in range(8):
                    rng = Random(f"{seed}:{env.key}:{meta['id']}:{attempt}")
                    placement = generate_scenario_placement(scenario, env, drivable, route, rng)
                    if placement.feasible:
                        objects = _objects([obj.to_manifest_dict() for obj in placement.objects])
                        valid, _, perturbed = verify_objects_on_route(
                            grid, drivable, objects, start, goal, radius, min_pass_margin_m=0.08)
                        if valid:
                            break
            if not valid or sorted(obj.asset for obj in objects) != sorted(obj["asset"] for obj in meta["objects"]):
                raise ValueError(f"{meta['id']}: cannot preserve the Source asset set at radius {radius} m")
            estimated = round(max(route.length_m, perturbed), 3)
            oracle = dict(source_case["oracle"], estimated_route_m=estimated,
                          max_arrival_s=min(source_case["oracle"]["max_arrival_s"], maximum))
            if oracle["min_arrival_s"] > oracle["max_arrival_s"]:
                raise ValueError(f"{meta['id']}: maximum arrival precedes the minimum")
            yield (
                dict(source_case, oracle=oracle, objects=[obj.to_suite_dict() for obj in objects]),
                dict(meta, objects=[obj.to_manifest_dict() for obj in objects], estimated_route_m=estimated,
                     max_arrival_s=oracle["max_arrival_s"], route_length_at_validation_radius_m=route.length_m,
                     adjusted_object_placement=adjusted, validated_radius_m=radius, robots=list(ROBOT_RADII),
                     feasible_by_robot=dict.fromkeys(ROBOT_RADII, True),
                     source_start_pose=meta["start_pose"], source_goal_pose=meta["goal_pose"],
                     start_pose=start_pose, goal_pose=goal_pose),
            )


def build(source=SOURCE, output=SUITES, max_arrival_s=180.0):
    if not math.isfinite(max_arrival_s) or max_arrival_s <= 0:
        raise ValueError("full-stage arrival cap must be positive")
    output.mkdir(parents=True, exist_ok=True)
    data = {}
    maps = {}
    university = yaml.safe_load(MAIN_FLOOR_CATALOG.read_text())
    for name in ENVIRONMENTS:
        suite = json.loads((source / f"source_suite_{name}.json").read_text())
        metadata = json.loads((source / f"source_manifest_{name}.json").read_text())
        cases = {case["id"]: case for case in suite["cases"]}
        if len(cases) != len(suite["cases"]) or len(cases) != EXPECTED_ROUTES[name] * len(SCENARIOS):
            raise ValueError(f"{name}: unexpected Source case count")
        routes = defaultdict(dict)
        for meta in metadata["cases"]:
            if (not meta["feasible"] or meta["scenario_id"] not in SCENARIOS
                    or meta["id"] not in cases or meta["route_features"]["direct_distance_m"] < 4):
                raise ValueError(f"{name}: invalid Source case {meta['id']}")
            variants = routes[meta["start_zone"], meta["goal_zone"]]
            if meta["scenario_id"] in variants:
                raise ValueError(f"{name}: duplicate scenario for a directed route")
            variants[meta["scenario_id"]] = meta
        if len(routes) != EXPECTED_ROUTES[name] or any(set(group) != set(SCENARIOS) for group in routes.values()):
            raise ValueError(f"{name}: incomplete directed-route × scenario grid")
        missing = PILOT_ROUTES[name].keys() - routes.keys()
        if missing:
            raise ValueError(f"{name}: stratified pilot routes missing from Source: {sorted(missing)}")
        env, map_yaml = _environment(name)
        maps[name] = str(map_yaml.relative_to(REPO))
        yaws = ({zone.name: zone.yaw_deg for zone in env.zones} if name == "hall_mu" else
                {zone: spec["pose"]["yaw"] for zone, spec in university["places"].items()})
        data[name] = list(_validated_cases(env, routes, metadata["seed"], cases, max_arrival_s, yaws))
    hall = _write_hall_overrides(output)
    hall_catalog_path = output / "pilot_hall_destinations.yaml"
    hall_catalog = yaml.safe_load(hall_catalog_path.read_text())
    for name, entries in data.items():
        for _, meta in entries:
            for endpoint in ("start", "goal"):
                zone = meta[f"{endpoint}_zone"]
                pose = meta[f"{endpoint}_pose"]
                xy = _pose(meta, f"{endpoint}_pose")
                if xy == _pose(meta, f"source_{endpoint}_pose"):
                    continue
                if name == "hall_mu":
                    catalog_pose = hall_catalog["places"][zone]["goals"]["source"]
                else:
                    catalog_pose = university["places"][zone]["pose"]
                catalog_pose.update(x=pose["x_m"], y=pose["y_m"])
    hall_catalog_path.write_text(yaml.safe_dump(hall_catalog, sort_keys=False, allow_unicode=True), encoding="utf-8")
    mainfloor_places = "mainfloor_places.yaml"
    (output / mainfloor_places).write_text(yaml.safe_dump(university, sort_keys=False, allow_unicode=True),
                                          encoding="utf-8")
    manifests = {}
    for stage in ("pilot", "full"):
        manifest = {"schema": 1, "stage": stage, "robots": ROBOT_RADII, "validation_maps": maps,
                    "max_arrival_s": PILOT_MAX_ARRIVAL_S if stage == "pilot" else max_arrival_s,
                    "hall_overrides": hall, "mainfloor_places": mainfloor_places,
                    "suites": {}, "cases": []}
        for name, entries in data.items():
            kept = entries
            if stage == "pilot":
                kept = []
                for case, meta in entries:
                    route = (meta["start_zone"], meta["goal_zone"])
                    stratum = PILOT_ROUTES[name].get(route)
                    if stratum is None:
                        continue
                    oracle = dict(case["oracle"], max_arrival_s=PILOT_MAX_ARRIVAL_S)
                    kept.append((dict(case, oracle=oracle),
                                 dict(meta, max_arrival_s=PILOT_MAX_ARRIVAL_S, pilot_stratum=stratum)))
            suite_name = f"{stage}_suite_{name}.json"
            _atomic_json(output / suite_name, {"cases": [case for case, _ in kept]})
            manifest["suites"][name] = suite_name
            manifest["cases"].extend(meta for _, meta in kept)
        _atomic_json(output / f"{stage}_manifest.json", manifest)
        manifests[stage] = manifest
    return manifests


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=SOURCE)
    parser.add_argument("--output-dir", type=Path, default=SUITES)
    parser.add_argument("--max-arrival-s", type=float, default=180, help="cap for the full suite only")
    args = parser.parse_args(argv)
    try:
        manifests = build(args.source_dir, args.output_dir, args.max_arrival_s)
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f"{exc}\n")
    for stage, manifest in manifests.items():
        cases = manifest["cases"]
        print(f"{stage}: {len(cases)} cases, {len(cases) * len(ROBOT_RADII) * len(APPROACHES)} configurations per simulator, "
              f"{sum(case['adjusted_object_placement'] for case in cases)} adjusted object placements")


if __name__ == "__main__":
    main()
