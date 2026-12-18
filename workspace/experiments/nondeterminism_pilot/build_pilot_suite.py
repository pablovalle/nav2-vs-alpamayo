"""Select matched Source routes and write simulator-compatible pilot suites."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
from statistics import median

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = HERE.parent / "test_generator" / "output"
OUTPUT = HERE / "output"
ENVIRONMENTS = ("g1_mainfloor", "hall_mu")
SCENARIOS = ("S0", "S1", "S2", "S3", "S4")


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _choose(routes, environment, count, min_turns, explicit):
    if explicit:
        missing = [route for route in explicit if route not in routes]
        if missing:
            raise ValueError(f"{environment}: unknown Source routes {missing}")
        return explicit
    eligible = [r for r in sorted(routes) if routes[r]["S0"]["route_features"]["num_turns"] >= min_turns]
    if len(eligible) < count:
        raise ValueError(f"{environment}: only {len(eligible)} routes meet --min-turns {min_turns}")
    length = lambda r: routes[r]["S0"]["route_features"]["nominal_length_m"]
    if count == 1:
        middle = median(map(length, routes))
        return [min(eligible, key=lambda route: (abs(length(route) - middle), route))]
    ordered = sorted(eligible, key=lambda route: (length(route), route))
    # Pick the middle of disjoint equal-count length strata.
    bounds = [i * len(ordered) // count for i in range(count + 1)]
    return [ordered[(lo + hi - 1) // 2] for lo, hi in zip(bounds, bounds[1:])]


def _write_hall_overrides(output):
    """Use Source goals with the Hall routing grid, leaving the Nav2 map intact."""
    navigation = REPO / "environments/hall_mu/navigation"
    floor = yaml.safe_load((navigation / "places.yaml").read_text())
    base_catalog = yaml.safe_load((navigation / floor["destinations_file"]).read_text())
    source_places = yaml.safe_load((SOURCE.parent / "hall_mu_places.yaml").read_text())["places"]
    places = {"start": base_catalog["places"]["start"]}
    for name, spec in source_places.items():
        pose = spec["pose"]
        # The rule backend matches the spoken destination in the Source prompt.
        aliases = list(dict.fromkeys([*spec["aliases"], spec["names"]["en"]]))
        places[name] = {
            "aliases": aliases, "names": spec["names"],
            "goals": {"source": {"x": pose["x"], "y": pose["y"], "yaw": pose.get("yaw_deg", 0)}},
        }
    catalog = {key: base_catalog[key] for key in ("schema", "units", "yaw_unit")}
    catalog["places"] = places
    floor["destinations_file"] = "pilot_hall_destinations.yaml"
    site = yaml.safe_load((navigation / "site.yaml").read_text())
    site["safety"]["ros__parameters"]["escort_places"] = list(places)
    site["nav2_escort"]["ros__parameters"]["face_places"] = list(source_places)
    for name, data in (("pilot_hall_places.yaml", floor), ("pilot_hall_destinations.yaml", catalog),
                       ("pilot_hall_site.yaml", site)):
        (output / name).write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return {"places": "pilot_hall_places.yaml", "site_params": "pilot_hall_site.yaml"}


def build(source=SOURCE, output=OUTPUT, routes_per_env=1, min_turns=2, route_ids=()):
    if routes_per_env < 1 or min_turns < 0:
        raise ValueError("routes-per-env must be positive and min-turns nonnegative")
    requested = defaultdict(list)
    for value in route_ids:
        env, sep, route = value.partition(":")
        start, arrow, goal = route.partition("->")
        if not (sep and arrow and start and goal and env in ENVIRONMENTS):
            raise ValueError(f"expected ENV:START->GOAL, got {value!r}")
        pair = start, goal
        if pair in requested[env]:
            raise ValueError(f"duplicate route {value!r}")
        requested[env].append(pair)

    output.mkdir(parents=True, exist_ok=True)
    manifest = {"schema": 1, "routes": [], "cases": [], "suites": {}}
    for env in ENVIRONMENTS:
        suite = json.loads((source / f"source_suite_{env}.json").read_text())
        metadata = json.loads((source / f"source_manifest_{env}.json").read_text())
        cases = {case["id"]: case for case in suite["cases"]}
        routes = defaultdict(dict)
        for case in metadata["cases"]:
            if case["scenario_id"] in SCENARIOS and case["feasible"]:
                routes[case["start_zone"], case["goal_zone"]][case["scenario_id"]] = case
        complete = {route: entries for route, entries in routes.items() if set(entries) == set(SCENARIOS)}
        chosen = _choose(complete, env, routes_per_env, min_turns, requested[env])
        selected = []
        for route in chosen:
            variants = complete[route]
            manifest["routes"].append({"environment": env, "start": route[0], "goal": route[1],
                                       **variants["S0"]["route_features"]})
            for scenario in SCENARIOS:
                case = variants[scenario]
                selected.append(cases[case["id"]])
                manifest["cases"].append(case)
        name = f"pilot_suite_{env}.json"
        write_json(output / name, {"cases": selected})
        manifest["suites"][env] = name
    manifest["hall_overrides"] = _write_hall_overrides(output)
    write_json(output / "pilot_manifest.json", manifest)
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=SOURCE)
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--routes-per-env", type=int, default=1)
    parser.add_argument("--min-turns", type=int, default=2)
    parser.add_argument("--route-ids", nargs="+", default=(), metavar="ENV:START->GOAL")
    args = parser.parse_args(argv)
    try:
        manifest = build(args.source_dir, args.output_dir, args.routes_per_env, args.min_turns, args.route_ids)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    for route in manifest["routes"]:
        print(f"{route['environment']}: {route['start']} -> {route['goal']}, "
              f"{route['nominal_length_m']} m, {route['num_turns']} turns")
    print(f"{len(manifest['cases'])} cases -> {args.output_dir}")


if __name__ == "__main__":
    main()
