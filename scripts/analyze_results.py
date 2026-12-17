"""Analyze simulator navigation repeatability and paired controller outcomes."""

import argparse
from collections import defaultdict
from itertools import combinations
import json
from pathlib import Path
from statistics import mean, median
import sys

import numpy as np
from scipy.stats import binomtest, rankdata, wilcoxon

from experiments.nondeterminism_pilot.analyze_pilot import _fmt, _table, _write, describe, numeric, values, yes
from .build_suites import APPROACHES, ROBOT_RADII
from .run_experiment import OUTPUT, SIMULATORS, _verdict, measure_trajectory, read_rows

GROUP = ("simulator", "robot", "approach", "environment", "scenario_id", "case_id")
SCORED = {"PASS", "FAIL", "TIMEOUT"}
PILOT_METRICS = ("arrival_sim_s", "spl", "min_clearance_m", "min_object_dist_m", "rms_planar_jerk_mps3")
CONVERGENCE_METRICS = ("arrival_sim_s", "rms_planar_jerk_mps3")
FULL_METRICS = (
    "arrival_sim_s", "end_to_end_wall_s", "xy_error_m", "path_length_m", "spl", "progress_ratio",
    "mean_speed_mps", "contact_steps", "keepout_samples", "min_clearance_m", "min_object_dist_m", "near_miss_steps",
    "rms_linear_acc_mps2", "rms_planar_jerk_mps3", "p95_planar_jerk_mps3", "max_planar_jerk_mps3",
    "rms_angular_vel_rps", "rms_angular_acc_rps2", "heading_oscillation_rad", "stuck_time_s", "stuck_ratio",
)
PROTOCOLS = ("n1", "n3", "n5", "n7", "adaptive_3_to_5")
STATS = tuple(describe([]))


def _average(samples):
    present = [value for value in samples if value is not None]
    return mean(present) if present else None


def _group(rows, fields):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[field] for field in fields)].append(row)
    return dict(sorted(groups.items()))


def _rates(rows):
    scored = [row for row in rows if row["status"] in SCORED]
    passes = sum(row["status"] == "PASS" for row in scored)
    contacts = [yes(row["contact_violation"]) for row in scored if row.get("contact_violation")]
    return scored, dict(n_runs=len(rows), n_scored=len(scored), n_errors=len(rows) - len(scored),
                        pass_count=passes, pass_rate=passes / len(scored) if scored else None,
                        is_flaky=0 < passes < len(scored) if scored else None,
                        n_contact_assessed=len(contacts), contact_violation_rate=_average(contacts))


def _summary(key, fields, rows, metrics):
    scored, rates = _rates(rows)
    result = {**dict(zip(fields, key)), **rates}
    for metric in metrics:
        result.update({f"{metric}_{stat}": value for stat, value in describe(values(scored, metric)).items()})
    return result


def _majority(outcomes):
    return sum(outcomes) * 2 > len(outcomes)


def convergence(rows):
    """Enumerate all subsets and all weighted 3→5 continuations of ten scored runs."""
    if len(rows) != 10 or any(row["status"] not in SCORED for row in rows):
        raise ValueError("pilot convergence requires exactly ten scored repetitions")
    labels = [row["status"] == "PASS" for row in rows]
    checks = [_verdict(row) for row in rows]
    measurements = {metric: [numeric(row, metric) for row in rows] for metric in CONVERGENCE_METRICS}
    references = {metric: _median_valid(numbers) for metric, numbers in measurements.items()}
    reference_vote = _majority(labels)
    result = dict(reference_pass=reference_vote, reference_tie=sum(labels) == 5,
                  **{f"reference_{metric}_median": value for metric, value in references.items()})
    universe = tuple(range(10))
    for name in PROTOCOLS:
        adaptive = name == "adaptive_3_to_5"
        size = 3 if adaptive else int(name[1])
        agreement = cost = total = 0
        errors = defaultdict(list)
        counts = defaultdict(int)
        for initial in combinations(universe, size):
            if adaptive and len({checks[i] for i in initial}) > 1:
                remaining = [i for i in universe if i not in initial]
                paths = ((initial + rest, 1) for rest in combinations(remaining, 2))
            else:
                paths = ((initial, 21 if adaptive else 1),)
            for indices, weight in paths:
                total += weight
                agreement += weight * (_majority([labels[i] for i in indices]) == reference_vote)
                cost += weight * len(indices)
                for metric, numbers in measurements.items():
                    sample = _median_valid(numbers[i] for i in indices)
                    reference = references[metric]
                    if sample is not None and reference is not None:
                        if reference != 0:
                            errors[metric].extend([100 * abs(sample - reference) / abs(reference)] * weight)
                            counts[metric] += weight
                        elif sample == 0:
                            errors[metric].extend([0] * weight)
                            counts[metric] += weight
        result[f"{name}_agreement"] = agreement / total
        result[f"{name}_mean_runs"] = cost / total
        for metric in measurements:
            result[f"{name}_{metric}_mare_pct"] = _average(errors[metric])
            result[f"{name}_{metric}_coverage"] = counts[metric] / total
    return result


def _median_valid(samples):
    present = [value for value in samples if value is not None]
    return median(present) if present else None


def _pilot(root, groups, target, expected):
    summaries, exact = [], []
    for key, rows in groups.items():
        summaries.append(_summary(key, GROUP, rows, PILOT_METRICS))
        first = [row for row in rows if 1 <= int(row["rep"]) <= 10]
        if len(first) == 10 and all(row["status"] in SCORED for row in first):
            exact.append({**dict(zip(GROUP, key)), **convergence(first)})
    _write(root / "pilot_case_summary.csv", tuple(summaries[0]), summaries)
    if exact:
        convergence_fields = tuple(exact[0])
    else:
        convergence_fields = (*GROUP, "reference_pass", "reference_tie",
                              *(f"reference_{metric}_median" for metric in CONVERGENCE_METRICS),
                              *(f"{name}_{field}" for name in PROTOCOLS for field in ("agreement", "mean_runs",
                                *(f"{metric}_{suffix}" for metric in CONVERGENCE_METRICS
                                  for suffix in ("mare_pct", "coverage")))))
    _write(root / "pilot_convergence.csv", convergence_fields, exact)
    if all(len(group) == 1 for group in groups.values()):
        errors = sum(row["n_errors"] for row in summaries)
        text = (
            "# Stratified navigation pilot\n\n"
            f"Observed {len(groups)} of {len(expected)} configurations ({errors} infrastructure errors).\n"
            "Each configuration has one execution. See `pilot_case_summary.csv` for the scores.\n\n"
            "A single repetition cannot estimate within-case repeatability or select a full-stage "
            "repetition count. The convergence CSV has no ten-run references.\n"
        )
        (root / "pilot_report.md").write_text(text, encoding="utf-8")
        return
    lines = ["# Navigation repeatability pilot", "", "## Experimental setup", "",
             "Cases are matched across controllers by robot, environment, directed route and scenario. "
             "The reference uses repetitions 1–10. PASS requires the suite oracles to pass. "
             "A 5–5 reference tie is classified as a failure. ERROR rows are excluded from scored metrics.", "",
             "Fixed protocols enumerate all subsets without replacement. Adaptive 3→5 stops when the first "
             "three runs agree in both status and contact violation. The adaptive paths weight each possible "
             "two-run continuation equally. Timing and jerk errors are relative to the reference median among "
             "available observations. Their coverage is the fraction of resamples with a defined relative error.", ""]
    strata = sorted({(key[0], key[2]) for key in expected} | {(key[0], key[2]) for key in groups})
    summaries_by_stratum = _group(summaries, ("simulator", "approach"))
    exact_by_stratum = _group(exact, ("simulator", "approach"))
    lines += _table(("Simulator", "Approach", "Configurations", "Scored references",
                     "Flaky pass verdicts", "Reference ties"),
                    [(sim, approach, len(summaries_by_stratum.get((sim, approach), ())),
                      len(exact_by_stratum.get((sim, approach), ())),
                      sum(row["is_flaky"] is True for row in summaries_by_stratum.get((sim, approach), ())),
                      sum(row["reference_tie"] for row in exact_by_stratum.get((sim, approach), ())))
                     for sim, approach in strata])
    lines += ["", "## Exact convergence against ten repetitions", ""]
    convergence_rows = []
    for sim, approach in strata:
        records = exact_by_stratum.get((sim, approach), ())
        for name in PROTOCOLS:
            measure = lambda field: _average(row[f"{name}_{field}"] for row in records)
            convergence_rows.append((sim, approach, name, len(records), _fmt(measure("agreement"), True),
                                     _fmt(measure("mean_runs")), _fmt(measure("arrival_sim_s_mare_pct")),
                                     _fmt(measure("arrival_sim_s_coverage"), True),
                                     _fmt(measure("rms_planar_jerk_mps3_mare_pct")),
                                     _fmt(measure("rms_planar_jerk_mps3_coverage"), True)))
    lines += _table(("Simulator", "Approach", "Protocol", "References", "Verdict agreement", "Mean runs",
                     "Arrival MARE (%)", "Arrival coverage", "Jerk MARE (%)", "Jerk coverage"), convergence_rows)
    candidates = []
    if all(key in exact_by_stratum for key in strata):
        for name in ("n3", "adaptive_3_to_5", "n5", "n7"):
            if all(mean(row[f"{name}_agreement"] for row in records) >= target for records in exact_by_stratum.values()):
                candidates.append((mean(row[f"{name}_mean_runs"] for row in exact), name))
    errors = sum(row["n_errors"] for row in summaries)
    compared_keys = {tuple(row[field] for field in GROUP) for row in exact}
    complete = len(exact) == len(summaries) and expected <= compared_keys
    lines += ["", "## Recommendation", "",
              f"The decision rule selects the lowest-cost candidate with at least {target:.0%} mean verdict "
              "agreement in every simulator and approach. Continuous-metric errors and coverage are reported separately."]
    if not complete:
        lines.append(f"Complete the ten-run reference for every pilot configuration before selecting the full-stage "
                     f"repetition count. Scored references available for {len(expected & compared_keys)} of "
                     f"{len(expected)} planned configurations.")
    elif candidates:
        cost, winner = min(candidates, key=lambda item: item[0])
        flags = {"n3": "--reps 3", "n5": "--reps 5", "n7": "--reps 7",
                 "adaptive_3_to_5": "--reps 3 --adaptive-max-reps 5"}
        lines.append(f"Use `{flags[winner]}` for the full stage. Estimated mean cost is {cost:.2f} runs per configuration.")
    else:
        lines.append("Use `--reps 10` if proceeding with the full stage. The tested lower-cost protocols "
                     "do not meet the agreement criterion across all simulator and approach strata.")
    lines += ["", "## Threats to validity", "",
              f"{errors} infrastructure error rows were excluded. The reference is an empirical majority from "
              "ten runs and the pilot samples few routes. Matched scenes and repeated simulations preserve "
              "shared geometry and execution conditions. The first repetition may carry additional recording load."]
    (root / "pilot_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _aggregate_case(rows):
    scored, rates = _rates(rows)
    return {
        "success": rates["pass_rate"] > 0.5 if scored else None,
        "contact_violation": rates["contact_violation_rate"] > 0.5 if rates["n_contact_assessed"] else None,
        **{metric: _median_valid(values(scored, metric)) for metric in FULL_METRICS},
    }


def _paired(left, right, binary):
    result = {"n_pairs": len(left)}
    if not left:
        return result
    if binary:
        a_only = sum(a and not b for a, b in zip(left, right))
        b_only = sum(b and not a for a, b in zip(left, right))
        discordant = a_only + b_only
        a_rate, b_rate = _average(left), _average(right)
        agreement = 1 - discordant / len(left)
        chance = a_rate * b_rate + (1 - a_rate) * (1 - b_rate)
        return dict(result, a_rate=a_rate, b_rate=b_rate, a_only=a_only, b_only=b_only,
                    agreement=agreement, cohens_kappa=(agreement - chance) / (1 - chance) if chance < 1 else None,
                    p_value=binomtest(a_only, discordant, 0.5).pvalue if discordant else 1.0)
    differences = np.round(np.asarray(left) - np.asarray(right), 12)
    test = wilcoxon(differences, alternative="two-sided") if np.any(differences) else None
    n = len(left)
    # Conventional marginal A12, with half credit for each tie.
    ranks = rankdata(np.concatenate((left, right)))
    a12 = (sum(ranks[:n]) - n * (n + 1) / 2) / (n * n)
    return dict(result, a_median=median(left), b_median=median(right),
                paired_median_difference=float(np.median(differences)), a12=float(a12),
                statistic=float(test.statistic) if test else 0.0, p_value=float(test.pvalue) if test else 1.0)


def _compare(left_cases, right_cases, robot, labels):
    matched = [key for key in sorted(left_cases.keys() & right_cases.keys()) if robot == "all" or key[0] == robot]
    for metric in ("success", "contact_violation", *FULL_METRICS):
        pairs = [(left_cases[key][metric], right_cases[key][metric]) for key in matched]
        pairs = [(x, y) for x, y in pairs if x is not None and y is not None]
        left, right = zip(*pairs) if pairs else ([], [])
        binary = metric in {"success", "contact_violation"}
        yield dict(labels, robot=robot, metric=metric, n_matched_configs=len(matched),
                   test="exact McNemar" if binary else "Wilcoxon signed-rank",
                   **_paired(left, right, binary))


def _label(row, side):
    return f"{row[f'simulator_{side}']} / {row[f'approach_{side}']}"


def _full(root, rows, groups):
    for suffix, fields in (("overall", ("robot", "approach")), ("by_scenario", ("robot", "approach", "scenario_id")),
                           ("by_env", ("robot", "approach", "environment"))):
        all_rows = [dict(row, robot="all") for row in rows]
        fields = ("simulator", *fields)
        summaries = [_summary(key, fields, group, FULL_METRICS)
                     for key, group in _group([*rows, *all_rows], fields).items()]
        _write(root / f"summary_{suffix}.csv", tuple(summaries[0]), summaries)
    cases = defaultdict(dict)
    for (sim, robot, approach, environment, scenario, case_id), group in groups.items():
        cases[sim, approach][robot, environment, scenario, case_id] = _aggregate_case(group)
    comparisons = []
    observed = {row["simulator"] for row in rows}
    for sim in sorted(observed):
        for a, b in combinations(APPROACHES, 2):
            labels = dict(comparison="within_simulator", simulator=sim, simulator_a=sim, simulator_b=sim,
                          approach_a=a, approach_b=b)
            for robot in (*ROBOT_RADII, "all"):
                comparisons.extend(_compare(cases[sim, a], cases[sim, b], robot, labels))
    a, b = SIMULATORS
    if {a, b} <= observed:
        for approach in APPROACHES:
            labels = dict(comparison="cross_simulator", simulator="both", simulator_a=a, simulator_b=b,
                          approach_a=approach, approach_b=approach)
            for robot in ROBOT_RADII:
                comparisons.extend(_compare(cases[a, approach], cases[b, approach], robot, labels))
    fields = ("comparison", "simulator", "simulator_a", "simulator_b", "approach_a", "approach_b", "robot",
              "metric", "n_matched_configs", "test", "n_pairs", "a_rate", "b_rate", "a_only", "b_only",
              "agreement", "cohens_kappa", "p_value", "a_median", "b_median", "paired_median_difference",
              "a12", "statistic")
    _write(root / "paired_comparisons.csv", fields, comparisons)
    lines = ["# MuJoCo and Isaac Sim navigation comparison", "", "## Experimental setup", "",
             "Controller comparisons pair cases within each simulator. Cross-simulator comparisons fix the "
             "controller. Both match robot, environment, directed route and scenario. Each "
             "configuration contributes one strict-majority verdict for PASS and contact violation, and one median "
             "per continuous metric. Ties in a binary verdict are classified as false. Infrastructure ERROR rows and "
             "missing metric observations are excluded. TIMEOUT counts as a failed run.", "",
             "Full descriptive CSVs pool scored repetitions. The paired comparisons give each matched configuration "
             "one observation per approach, including when adaptive repetition counts vary.", "",
             "## Paired binary outcomes", ""]
    binary_rows = [row for row in comparisons if row["test"] == "exact McNemar"]
    lines += _table(("Robot", "A", "B", "Outcome", "Pairs", "A rate", "B rate", "Agreement", "Cohen's κ", "Exact p"),
                    [(row["robot"], _label(row, "a"), _label(row, "b"), row["metric"], row["n_pairs"],
                      _fmt(row.get("a_rate"), True), _fmt(row.get("b_rate"), True), _fmt(row.get("agreement"), True),
                      _fmt(row.get("cohens_kappa")), _fmt(row.get("p_value"))) for row in binary_rows])
    lines += ["", "## Paired continuous outcomes", "",
              "Each row reports the median paired difference (A − B) and the marginal Vargha–Delaney Â₁₂ "
              "for the two matched sets of case medians. Â₁₂ above 0.5 means higher values for A. See "
              "`paired_comparisons.csv` for all metrics.", ""]
    featured = ("arrival_sim_s", "spl", "contact_steps", "min_clearance_m", "min_object_dist_m", "rms_planar_jerk_mps3")
    lines += _table(("Robot", "A", "B", "Metric", "Pairs", "Median A − B", "Â₁₂", "Wilcoxon p"),
                    [(row["robot"], _label(row, "a"), _label(row, "b"), row["metric"], row["n_pairs"],
                      _fmt(row.get("paired_median_difference")), _fmt(row.get("a12")), _fmt(row.get("p_value")))
                     for row in comparisons if row["metric"] in featured])
    lines += ["", "## Threats to validity", "",
              "The tests use unadjusted p-values. Reuse of routes across scenarios and robots can correlate case "
              "outcomes. Continuous tests use complete pairs, so availability may depend on the controller. "
              "Arrival-time estimates among observed arrivals and 2D distances to added furniture answer different "
              "questions from completion and physical contact. Raw contact steps and LiDAR clearance also depend on simulator sampling and sensor placement. Cohen’s κ is undefined when both marginal verdicts are constant and agree."]
    (root / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def analyze(input_path, output, stage, *, recompute=False, target=0.95):
    rows = list(read_rows(input_path).values())
    if not rows:
        raise ValueError("no run rows are available for analysis")
    if any(row["stage"] != stage for row in rows):
        raise ValueError(f"{input_path} contains rows from another stage")
    manifest_path = input_path.parent / "manifest.json"
    manifest = json.loads(manifest_path.read_text()) if recompute or manifest_path.is_file() else None
    if recompute:
        cases = {(case["environment"], case["id"]): case for case in manifest["cases"]}
        for row in rows:
            if row["trajectory_path"]:
                path = input_path.parent / row["trajectory_path"]
                metrics = measure_trajectory(path, cases[row["environment"], row["case_id"]], row["robot"], row)
                row.update({name: "" if value is None else str(value) for name, value in metrics.items()})
    output.mkdir(parents=True, exist_ok=True)
    groups = _group(rows, GROUP)
    if stage == "pilot":
        planned = input_path.parent / "requested_simulators.json"
        simulators = set(json.loads(planned.read_text())) if planned.is_file() else set()
        simulators.update(row["simulator"] for row in rows)
        expected = {(sim, robot, approach, case["environment"], case["scenario_id"], case["id"])
                    for sim in simulators for robot in ROBOT_RADII
                    for approach in APPROACHES for case in manifest["cases"]} if manifest else set(groups)
        requested = input_path.parent / "requested_configurations.json"
        if requested.is_file():
            expected = set(map(tuple, json.loads(requested.read_text())))
        _pilot(output, groups, target, expected)
    else:
        _full(output, rows, groups)
    return len(rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("pilot", "full"), required=True)
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--input", type=Path)
    parser.add_argument("--recompute-trajectories", action="store_true")
    parser.add_argument("--agreement-target", type=float, default=0.95)
    args = parser.parse_args(argv)
    if args.recompute_trajectories and args.stage != "full":
        parser.error("--recompute-trajectories is available for the full stage")
    if not 0 < args.agreement_target <= 1:
        parser.error("--agreement-target must be in (0, 1]")
    root = args.output_dir / args.stage
    try:
        count = analyze(args.input or root / "runs.csv", root, args.stage,
                        recompute=args.recompute_trajectories, target=args.agreement_target)
    except (ValueError, KeyError, OSError) as exc:
        print(f"Analysis error: {exc}", file=sys.stderr)
        return 2
    print(f"{args.stage}: analyzed {count} rows, reports at {root}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
