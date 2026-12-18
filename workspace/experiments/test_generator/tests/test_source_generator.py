"""Automated verification tests for the Modo 2 Source test generator."""

from __future__ import annotations

import json
import math
import re

import pytest

from experiments.test_generator.generate_sources import generate_environment_sources, valid_directed_pairs
from experiments.test_generator.maps import load_environment
from experiments.test_generator.scenarios import ASSET_CATALOG, SCENARIOS

IDENTIFIER = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}")
ALLOWED_CASE_KEYS = {"id", "map", "start", "instruction", "objects", "pedestrians", "oracle"}
ALLOWED_ORACLE_KEYS = {
    "goal",
    "xy_tolerance_m",
    "yaw_tolerance_deg",
    "min_arrival_s",
    "max_arrival_s",
    "estimated_route_m",
    "forbidden_goal",
    "max_contact_steps",
    "required_pedestrian_completions",
}
ALLOWED_OBJECT_KEYS = {"x_m", "y_m", "radius_m", "height_m", "type", "id", "yaw_deg", "width_m", "depth_m", "asset"}
ALLOWED_SIM_TYPES = {"cylinder", "chair", "table", "bin", "box"}


@pytest.mark.parametrize(
    ("env_key", "expected_zones", "expected_routes", "expected_cases"),
    [
        ("g1_mainfloor", 6, 28, 140),
        ("hall_mu", 7, 42, 210),
    ],
)
def test_source_counts_symmetry_and_feasibility(env_key, expected_zones, expected_routes, expected_cases):
    env = load_environment(env_key)
    assert len(env.zones) == expected_zones
    assert all(z.name != "start" for z in env.zones)

    pairs = valid_directed_pairs(env, min_distance_m=4.0)
    assert len(pairs) == expected_routes
    pair_names = {(a.name, b.name) for a, b in pairs}
    for a, b in pairs:
        assert math.dist(a.xy, b.xy) >= 4.0
        assert (b.name, a.name) in pair_names, f"Missing reverse route for {a.name} -> {b.name}"

    suite, manifest, stats = generate_environment_sources(env, seed=42)
    assert stats["total_cases"] == expected_cases
    assert stats["infeasible_cases"] == 0, f"Infeasible cases: {stats['infeasible_details']}"
    assert len(suite["cases"]) == expected_cases
    assert len(manifest["cases"]) == expected_cases
    assert [scenario.id for scenario in SCENARIOS] == ["S0", "S1", "S2", "S3", "S4"]
    expected_assets = {asset for asset in ASSET_CATALOG if asset.startswith("hall_") == (env_key == "hall_mu")}
    assert {obj["asset"] for case in manifest["cases"] for obj in case["objects"]} == expected_assets

    # Verify strict compatibility with rcpt_mujoco & rcpt_isaacsim suite.py allowlists
    seen_ids = set()
    for case, meta in zip(suite["cases"], manifest["cases"]):
        assert set(case.keys()) <= ALLOWED_CASE_KEYS
        assert IDENTIFIER.fullmatch(case["id"])
        assert case["id"].casefold() not in seen_ids
        seen_ids.add(case["id"].casefold())
        assert set(case["oracle"].keys()) <= ALLOWED_ORACLE_KEYS
        assert case["oracle"]["max_arrival_s"] > 0

        if meta["scenario_id"] == "S0":
            assert case["objects"] == []
        else:
            assert len(case["objects"]) == (2 if meta["scenario_id"] in {"S2", "S4"} else 1)
            assert [obj["asset"] for obj in case["objects"]] == [obj["asset"] for obj in meta["objects"]]
            for obj in case["objects"]:
                assert obj["id"].startswith(meta["scenario_id"].lower() + "-")
                assert set(obj.keys()) <= ALLOWED_OBJECT_KEYS
                assert obj["type"] in ALLOWED_SIM_TYPES
                assert obj["width_m"] > 0 and obj["depth_m"] > 0 and obj["height_m"] > 0


def test_deterministic_generation():
    env = load_environment("g1_mainfloor")
    s1, m1, _ = generate_environment_sources(env, scenario_ids=("S0", "S1", "S2", "S3"), seed=123)
    s2, m2, _ = generate_environment_sources(env, scenario_ids=("S0", "S1", "S2", "S3"), seed=123)
    assert json.dumps(s1, sort_keys=True) == json.dumps(s2, sort_keys=True)
    assert json.dumps(m1, sort_keys=True) == json.dumps(m2, sort_keys=True)
