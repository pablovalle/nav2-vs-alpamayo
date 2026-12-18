"""Modo 2 per-route obstacle scenario generators (S0-S4) using movable environment assets."""

from __future__ import annotations

from dataclasses import dataclass
import math
from random import Random

import numpy as np

from .maps import EnvironmentSpec
from .planner import PlacedObject, RouteAnalysis, verify_objects_on_route


# Native movable assets that ALREADY exist in each environment's MuJoCo & Isaac Sim scenes.
# Dimensions (width_m, depth_m, height_m, sim_type) are extracted directly from the 3D scene models:
#   - g1_mainfloor: receptionist_mujoco/src/rcpt_mujoco/rcpt_mujoco/mainfloor_scene.py
#   - hall_mu:      environments/hall_mu/scene/hall.xml (built by environments/hall_mu/scripts/build_scene.py)
# sim_type strictly matches FURNITURE_SIZES in rcpt_mujoco & rcpt_isaacsim suite.py
# ('box', 'chair', 'table', 'bin') so generated suites load out-of-the-box in both simulators.
ASSET_CATALOG: dict[str, tuple[float, float, float, str]] = {
    # --- g1_mainfloor (University / Edificio 4) ---
    "cafe_stool": (0.453, 0.453, 0.759, "chair"),
    "cafe_table": (0.834, 0.770, 1.065, "table"),
    "lounge_table": (1.020, 0.542, 0.426, "table"),
    "lounge_sofa": (1.772, 0.821, 0.827, "chair"),
    # --- hall_mu (Hall MU / AS Fabrik) ---
    "hall_recycling_bin": (0.294, 0.294, 0.732, "bin"),
    "hall_chair": (0.624, 0.494, 0.876, "chair"),
    "hall_armchair": (0.890, 0.862, 0.772, "chair"),
    "hall_round_table": (1.000, 1.000, 0.747, "table"),
    "hall_queue_post": (0.280, 0.280, 0.924, "bin"),
}

# Per-environment role -> native asset mapping for scenarios S1-S4.
ENV_SCENARIO_ASSETS: dict[str, dict[str, object]] = {
    "g1_mainfloor": {
        "s1_seating": "lounge_sofa",
        "s2_pairs": (("lounge_table", "cafe_stool"), ("cafe_stool", "cafe_stool")),
        "s3_low_or_slim": "lounge_table",
        "s4_combos": (
            ("cafe_table", "cafe_stool", 0.96),
            ("lounge_table", "cafe_stool", 1.04),
            ("cafe_stool", "cafe_stool", 0.72),
        ),
    },
    "hall_mu": {
        "s1_seating": "hall_armchair",
        "s2_pairs": (("hall_recycling_bin", "hall_chair"), ("hall_chair", "hall_chair")),
        "s3_low_or_slim": "hall_queue_post",
        "s4_combos": (
            ("hall_round_table", "hall_chair", 1.12),
            ("hall_recycling_bin", "hall_chair", 0.76),
            ("hall_chair", "hall_chair", 0.86),
        ),
    },
}


@dataclass(frozen=True)
class ScenarioSpec:
    id: str
    slug: str
    description: str


SCENARIOS: tuple[ScenarioSpec, ...] = (
    ScenarioSpec("S0", "clean", "Nominal clean map without added movable obstacles."),
    ScenarioSpec("S1", "rotated_seating", "Rotated native lounge sofa/armchair (~35-48 deg) protruding into the route edge (lounge_sofa in g1_mainfloor; hall_armchair in hall_mu)."),
    ScenarioSpec("S2", "chicane", "Two staggered native objects on opposite sides forcing an S-curve maneuver."),
    ScenarioSpec("S3", "low_or_slim_profile", "Low-profile or slim-profile native obstacle testing LiDAR/perception limits (lounge_table 42.6 cm in g1_mainfloor; hall_queue_post in hall_mu)."),
    ScenarioSpec("S4", "partial_block_detour", "Multi-object partial blockage of the nominal centerline using native table + seat forcing a wider detour."),
)

SCENARIO_MAP: dict[str, ScenarioSpec] = {s.id: s for s in SCENARIOS}


@dataclass(frozen=True)
class ScenarioPlacementResult:
    scenario: ScenarioSpec
    objects: tuple[PlacedObject, ...]
    perturbed_length_m: float
    feasible: bool
    note: str = ""


def _make_object(
    obj_id: str,
    asset: str,
    x_m: float,
    y_m: float,
    yaw_deg: float,
    role: str = "obstacle",
) -> PlacedObject:
    w, d, h, sim_type = ASSET_CATALOG[asset]
    return PlacedObject(
        id=obj_id,
        asset=asset,
        sim_type=sim_type,
        x_m=float(x_m),
        y_m=float(y_m),
        yaw_deg=math.remainder(float(yaw_deg), 360.0),
        width_m=w,
        depth_m=d,
        height_m=h,
        role=role,
    )


def _sample_route_pose(route: RouteAnalysis, fraction: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Interpolate (point, tangent, normal, heading_deg) at arc-length fraction in [0, 1]."""
    target_s = float(np.clip(fraction, 0.0, 1.0)) * route.length_m
    idx = int(np.searchsorted(route.arc_lengths, target_s))
    idx = max(0, min(idx, len(route.waypoints) - 1))
    pt = route.waypoints[idx]
    tan = route.tangents[idx]
    nor = route.normals[idx]
    heading_deg = math.degrees(math.atan2(float(tan[1]), float(tan[0])))
    return pt, tan, nor, heading_deg


def _candidate_fractions(center: float, spread: float = 0.30, step: float = 0.04) -> list[float]:
    """Return fractions ordered outward from center inside [0.16, 0.84]."""
    offsets = [0.0]
    k = 1
    while k * step <= spread + 1e-9:
        offsets.append(k * step)
        offsets.append(-k * step)
        k += 1
    out = []
    for off in offsets:
        f = round(center + off, 4)
        if 0.16 <= f <= 0.84:
            out.append(f)
    return out


def _try_single_object(
    env: EnvironmentSpec,
    base_drivable: np.ndarray,
    route: RouteAnalysis,
    asset: str,
    obj_id: str,
    yaw_offset_deg: float,
    lateral_offsets_m: tuple[float, ...],
    rng: Random,
    center_fraction: float = 0.50,
    min_pass_margin_m: float = 0.14,
    role: str = "obstacle",
) -> tuple[tuple[PlacedObject, ...], float] | None:
    sides = [-1.0, 1.0]
    rng.shuffle(sides)
    for margin in (min_pass_margin_m, 0.08):
        for frac in _candidate_fractions(center_fraction):
            pt, _, nor, hdg = _sample_route_pose(route, frac)
            for lat in lateral_offsets_m:
                side_list = [1.0] if abs(lat) < 1e-6 else sides
                for side in side_list:
                    xy = pt + (side * lat) * nor
                    yaw = hdg + side * yaw_offset_deg
                    obj = _make_object(obj_id, asset, float(xy[0]), float(xy[1]), yaw, role=role)
                    ok, _, plen = verify_objects_on_route(
                        env.grid,
                        base_drivable,
                        (obj,),
                        route.start_xy,
                        route.goal_xy,
                        env.robot_radius_m,
                        min_pass_margin_m=margin,
                    )
                    if ok:
                        return (obj,), plen
    return None


def _place_s1_rotated_seating(
    env: EnvironmentSpec, base_drivable: np.ndarray, route: RouteAnalysis, rng: Random
) -> ScenarioPlacementResult:
    spec = SCENARIO_MAP["S1"]
    asset = str(ENV_SCENARIO_ASSETS[env.key]["s1_seating"])
    # A sampled angle can make a wide sofa block a narrow passage. Try
    # other angles within the same range before rejecting the placement.
    for yaw_rot in (rng.uniform(35.0, 48.0), 41.5, 35.0, 48.0):
        res = _try_single_object(
            env,
            base_drivable,
            route,
            asset=asset,
            obj_id=f"s1-{asset}-01",
            yaw_offset_deg=yaw_rot,
            lateral_offsets_m=(0.45, 0.65, 0.30, 0.85, 0.15, 0.0),
            rng=rng,
            center_fraction=0.50,
            min_pass_margin_m=0.14,
            role="rotated_seating",
        )
        if res is not None:
            return ScenarioPlacementResult(spec, res[0], res[1], True)
    return ScenarioPlacementResult(spec, (), route.length_m, False, "no feasible rotated-seating placement")


def _place_s2_chicane(
    env: EnvironmentSpec, base_drivable: np.ndarray, route: RouteAnalysis, rng: Random
) -> ScenarioPlacementResult:
    spec = SCENARIO_MAP["S2"]
    first_side = rng.choice((-1.0, 1.0))
    # Alternate left/right native objects separated along the path by >= 2.0 m.
    min_sep_m = min(2.4, max(1.6, route.length_m * 0.22))
    pair_assets = ENV_SCENARIO_ASSETS[env.key]["s2_pairs"]
    station_pairs = (
        (0.35, 0.65),
        (0.30, 0.62),
        (0.38, 0.70),
        (0.28, 0.58),
        (0.42, 0.72),
        (0.25, 0.75),
    )

    for a1, a2 in pair_assets:
        for margin in (0.14, 0.08):
            for f1, f2 in station_pairs:
                p1, _, n1, h1 = _sample_route_pose(route, f1)
                p2, _, n2, h2 = _sample_route_pose(route, f2)
                if math.dist((float(p1[0]), float(p1[1])), (float(p2[0]), float(p2[1]))) < min_sep_m:
                    continue
                for lat in (0.28, 0.42, 0.15, 0.55):
                    for s1 in (first_side, -first_side):
                        s2 = -s1
                        xy1 = p1 + (s1 * lat) * n1
                        xy2 = p2 + (s2 * lat) * n2
                        o1 = _make_object("s2-chicane-01", a1, float(xy1[0]), float(xy1[1]), h1 + s1 * 15.0, "chicane_1")
                        o2 = _make_object("s2-chicane-02", a2, float(xy2[0]), float(xy2[1]), h2 + s2 * 15.0, "chicane_2")
                        ok, _, plen = verify_objects_on_route(
                            env.grid,
                            base_drivable,
                            (o1, o2),
                            route.start_xy,
                            route.goal_xy,
                            env.robot_radius_m,
                            min_pass_margin_m=margin,
                        )
                        if ok:
                            return ScenarioPlacementResult(spec, (o1, o2), plen, True)
    return ScenarioPlacementResult(spec, (), route.length_m, False, "no feasible chicane placement")


def _place_s3_low_or_slim_profile(
    env: EnvironmentSpec, base_drivable: np.ndarray, route: RouteAnalysis, rng: Random
) -> ScenarioPlacementResult:
    spec = SCENARIO_MAP["S3"]
    asset = str(ENV_SCENARIO_ASSETS[env.key]["s3_low_or_slim"])
    res = _try_single_object(
        env,
        base_drivable,
        route,
        asset=asset,
        obj_id=f"s3-{asset}-01",
        yaw_offset_deg=rng.uniform(-20.0, 20.0),
        lateral_offsets_m=(0.0, 0.15, 0.30, 0.45, 0.60),
        rng=rng,
        center_fraction=0.50,
        min_pass_margin_m=0.14,
        role="low_or_slim_obstacle",
    )
    if res is not None:
        return ScenarioPlacementResult(spec, res[0], res[1], True)
    return ScenarioPlacementResult(spec, (), route.length_m, False, "no feasible low/slim-profile placement")


def _place_s4_partial_block_detour(
    env: EnvironmentSpec, base_drivable: np.ndarray, route: RouteAnalysis, rng: Random
) -> ScenarioPlacementResult:
    """Place a 2-object side-by-side barrier across the nominal centerline where a bypass/detour exists."""
    spec = SCENARIO_MAP["S4"]
    sides = [-1.0, 1.0]
    rng.shuffle(sides)
    combos = ENV_SCENARIO_ASSETS[env.key]["s4_combos"]

    for a1, a2, sep_lat in combos:
        for margin in (0.12, 0.08):
            for frac in _candidate_fractions(0.50, spread=0.30, step=0.04):
                pt, tan, nor, hdg = _sample_route_pose(route, frac)
                for shift in (0.0, 0.25, -0.25, 0.45, -0.45, 0.65, -0.65):
                    for side in sides:
                        xy1 = pt + (shift - side * sep_lat * 0.45) * nor
                        xy2 = pt + (shift + side * sep_lat * 0.55) * nor + 0.12 * tan
                        o1 = _make_object("s4-block-01", a1, float(xy1[0]), float(xy1[1]), hdg + 90.0, "partial_block_1")
                        o2 = _make_object("s4-block-02", a2, float(xy2[0]), float(xy2[1]), hdg + side * 75.0, "partial_block_2")
                        ok, _, plen = verify_objects_on_route(
                            env.grid,
                            base_drivable,
                            (o1, o2),
                            route.start_xy,
                            route.goal_xy,
                            env.robot_radius_m,
                            min_pass_margin_m=margin,
                        )
                        if ok:
                            return ScenarioPlacementResult(spec, (o1, o2), plen, True)
    return ScenarioPlacementResult(spec, (), route.length_m, False, "no feasible partial-block detour placement")


_DISPATCH = {
    "S1": _place_s1_rotated_seating,
    "S2": _place_s2_chicane,
    "S3": _place_s3_low_or_slim_profile,
    "S4": _place_s4_partial_block_detour,
}


def generate_scenario_placement(
    scenario_id: str,
    env: EnvironmentSpec,
    base_drivable: np.ndarray,
    route: RouteAnalysis,
    rng: Random,
) -> ScenarioPlacementResult:
    """Generate a verified Modo 2 per-route obstacle placement for scenario_id in S0..S4."""
    if scenario_id not in SCENARIO_MAP:
        raise ValueError(f"Unknown scenario {scenario_id!r}. Valid: {', '.join(SCENARIO_MAP)}")
    spec = SCENARIO_MAP[scenario_id]
    if scenario_id == "S0":
        return ScenarioPlacementResult(spec, (), route.length_m, True)
    return _DISPATCH[scenario_id](env, base_drivable, route, rng)
