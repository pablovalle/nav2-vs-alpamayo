"""Analyze exact repetition agreement and paired simulator outcomes."""

import argparse
from collections import defaultdict
import csv
from itertools import combinations
import math
from pathlib import Path
from statistics import mean, median, quantiles, stdev

from .build_pilot_suite import HERE
from .run_pilot import SIMULATORS

METRICS = ("arrival_sim_s", "xy_error_m", "contact_steps")
SIZES = (1, 3, 5, 7)
GROUP = ("simulator", "environment", "scenario_id", "case_id")
SCORED = {"PASS", "FAIL", "TIMEOUT"}


def yes(value):
    return value.strip().casefold() in {"true", "1", "yes"}


def numeric(row, key):
    raw = row.get(key, "").strip()
    if not raw:
        return None
    value = float(raw)
    if not math.isfinite(value):
        raise ValueError(f"{key} must be finite")
    return value


def values(rows, key):
    return [value for row in rows if (value := numeric(row, key)) is not None]


def describe(samples):
    if not samples:
        return dict(median=None, iqr=None, mean=None, std=None, cv_pct=None)
    center = mean(samples)
    q1, _, q3 = quantiles(samples, n=4, method="inclusive") if len(samples) > 1 else samples * 3
    sigma = stdev(samples) if len(samples) > 1 else None
    return dict(median=median(samples), iqr=q3 - q1, mean=center, std=sigma,
                cv_pct=100 * sigma / abs(center) if sigma is not None and center != 0 else None)


def summarize(key, rows):
    scored = [row for row in rows if row["status"] in SCORED]
    passes = sum(row["status"] == "PASS" for row in scored)
    rate = passes / len(scored) if scored else None
    assessed = [row for row in scored if row.get("contact_violation", "").strip()]
    out = dict(zip(GROUP, key), n_runs=len(rows), n_scored=len(scored), n_errors=len(rows) - len(scored),
               pass_count=passes, pass_rate=rate, is_flaky=0 < rate < 1 if rate is not None else None,
               contact_violation_rate=sum(yes(row["contact_violation"]) for row in assessed) / len(assessed)
               if assessed else None)
    for metric in METRICS:
        for field, value in describe(values(scored, metric)).items():
            out[f"{metric}_{field}"] = value
    return out


def _majority(passes, size):
    return 2 * passes > size


def convergence(rows):
    """Enumerate subsets of the same ten reference repetitions without replacement."""
    if len(rows) != 10 or any(row["status"] not in SCORED for row in rows):
        raise ValueError("convergence requires ten scored repetitions")
    outcomes = [row["status"] == "PASS" for row in rows]
    arrivals = [numeric(row, "arrival_sim_s") for row in rows]
    observed = [a for a in arrivals if a is not None]
    reference = median(observed) if observed else None
    total_pass = sum(outcomes)
    verdict = _majority(total_pass, 10)
    result = {"reference_pass": verdict, "reference_tie": total_pass == 5,
              "reference_pass_count": total_pass, "reference_arrival_median_s": reference,
              "reference_arrival_n": len(observed)}
    for size in SIZES:
        count = math.comb(10, size)
        agreement = 0
        errors = []
        covered = 0
        for indices in combinations(range(10), size):
            agreement += _majority(sum(outcomes[i] for i in indices), size) == verdict
            if size != 7:
                times = [arrivals[i] for i in indices if arrivals[i] is not None]
                covered += bool(times)
                if times and reference:
                    errors.append(abs(median(times) - reference) / abs(reference))
        result[f"n{size}_agreement"] = agreement / count
        if size != 7:
            result[f"n{size}_arrival_mare_pct"] = 100 * mean(errors) if errors else None
            result[f"n{size}_arrival_coverage"] = covered / count

    agreed_paths = early = 0
    continuations = math.comb(7, 2)
    for initial in combinations(range(10), 3):
        used = sum(outcomes[i] for i in initial)
        if used in (0, 3):
            early += 1
            if _majority(used, 3) == verdict:
                agreed_paths += continuations
        else:
            remaining = [i for i in range(10) if i not in initial]
            agreed_paths += sum(_majority(used + outcomes[i] + outcomes[j], 5) == verdict
                                for i, j in combinations(remaining, 2))
    result["adaptive_3_to_5_agreement"] = agreed_paths / (math.comb(10, 3) * continuations)
    result["adaptive_3_to_5_mean_runs"] = 5 - 2 * early / math.comb(10, 3)
    result["adaptive_3_to_5_saved_vs_5"] = 5 - result["adaptive_3_to_5_mean_runs"]
    return result


def _reference(rows):
    indexed = {int(row["rep"]): row for row in rows}
    return [indexed[i] for i in range(1, 11) if i in indexed and indexed[i]["status"] in SCORED]


def paired(reference):
    """Pair complete cases by environment, scenario and ID."""
    from scipy.stats import wilcoxon

    left, right = SIMULATORS
    pairs = [(rows, reference[(right, *key)])
             for (sim, *key), rows in reference.items()
             if sim == left and (right, *key) in reference]
    axes = [(sum(row["status"] == "PASS" for row in a) > 5,
             sum(row["status"] == "PASS" for row in b) > 5) for a, b in pairs]
    n = len(axes)
    both_pass = sum(a and b for a, b in axes)
    a_only = sum(a and not b for a, b in axes)
    b_only = sum(b and not a for a, b in axes)
    both_fail = n - both_pass - a_only - b_only
    observed = (both_pass + both_fail) / n if n else None
    a_rate, b_rate = ((both_pass + a_only) / n, (both_pass + b_only) / n) if n else (0, 0)
    expected = a_rate * b_rate + (1 - a_rate) * (1 - b_rate)
    discordant = a_only + b_only
    p_exact = min(1.0, 2 * sum(math.comb(discordant, i) for i in range(min(a_only, b_only) + 1))
                  / (2 ** discordant)) if n else None
    verdict = dict(n_pairs=n, both_pass=both_pass, mujoco_only_pass=a_only, isaacsim_only_pass=b_only,
                   both_fail=both_fail, agreement=observed,
                   cohen_kappa=(observed - expected) / (1 - expected) if n and expected < 1 else None,
                   mcnemar_exact_p=p_exact)

    metrics = []
    for metric in ("arrival_sim_s", "contact_steps"):
        medians = [(median(x), median(y)) for a, b in pairs
                   if (x := values(a, metric)) and (y := values(b, metric))]
        count = len(medians)
        diffs = [round(a - b, 12) for a, b in medians]
        if any(diffs):
            result = wilcoxon(diffs, zero_method="wilcox", alternative="two-sided", method="auto")
            w, p = float(result.statistic), float(result.pvalue)
        else:
            w, p = (0.0, 1.0) if count else (None, None)
        # Standard Vargha–Delaney is across all cross-simulator case medians.
        # The paired superiority statistic reports the within-case counterpart.
        a12 = (sum((a > b) + .5 * (a == b) for a, _ in medians for _, b in medians) / count ** 2
               if count else None)
        metrics.append(dict(metric=metric, n_pairs=count, nonzero_pairs=sum(d != 0 for d in diffs),
                            median_delta_mujoco_minus_isaacsim=median(diffs) if count else None,
                            wilcoxon_w=w, wilcoxon_p=p, vargha_delaney_a12=a12,
                            paired_superiority=(mean((d > 0) + .5 * (d == 0) for d in diffs) if count else None)))
    return verdict, metrics


def _average(rows, key):
    present = [row[key] for row in rows if row[key] is not None]
    return mean(present) if present else None


def _table(headers, rows):
    return ["| " + " | ".join(headers) + " |",
            "| " + " | ".join("---" for _ in headers) + " |",
            *["| " + " | ".join(map(str, row)) + " |" for row in rows]]


def _fmt(number, percent=False):
    if number is None:
        return "—"
    return f"{100 * number:.1f}%" if percent else f"{number:.4g}"


def report(summaries, results, verdict, metrics):
    lines = ["# Multi-fidelity nondeterminism pilot", "", "## Experimental setup", "",
             "Matched Source cases use the same route, scenario, instruction, and obstacle poses in both simulators. "
             "Each repetition is a fresh headless ROS/Nav2 session with the rule-based NLU. "
             "The reference uses repetitions 1–10. A 5–5 tie is scored as FAIL.", ""]
    lines += _table(("Simulator", "Cases", "Runs", "Unscored errors", "Flaky cases", "Complete reference cases"),
                    [(sim, len(rows), sum(r["n_runs"] for r in rows), sum(r["n_errors"] for r in rows),
                      sum(r["is_flaky"] is True for r in rows), sum(r["simulator"] == sim for r in results))
                     for sim in SIMULATORS if (rows := [r for r in summaries if r["simulator"] == sim])])
    lines += ["", "## Exact agreement with ten repetitions", ""]
    columns = ("Simulator", "Protocol", "Complete cases", "Majority agreement", "Mean runs",
               "Arrival median relative error (%)", "Arrival sample coverage")
    table = []
    by_simulator = {sim: [r for r in results if r["simulator"] == sim] for sim in SIMULATORS}
    for sim, rows in by_simulator.items():
        if not rows:
            continue
        for n in SIZES:
            table.append((sim, f"n = {n}", len(rows), _fmt(_average(rows, f"n{n}_agreement"), True), n,
                          _fmt(_average(rows, f"n{n}_arrival_mare_pct")) if n != 7 else "—",
                          _fmt(_average(rows, f"n{n}_arrival_coverage"), True) if n != 7 else "—"))
        table.append((sim, "adaptive 3→5", len(rows), _fmt(_average(rows, "adaptive_3_to_5_agreement"), True),
                      _fmt(_average(rows, "adaptive_3_to_5_mean_runs")), "—", "—"))
    lines += _table(columns, table)
    tied = sum(r["reference_tie"] for r in results)
    lines += ["", f"Reference ties: {tied}. Agreement and arrival errors are macro-averaged over cases. "
              "Arrival errors are conditional on observing an arrival in the subset and having a nonzero reference median. "
              "Coverage reports the fraction of subsets with a measured arrival.", "",
              "## Paired simulator comparison", ""]
    lines += _table(("Pairs", "Agreement", "Cohen’s κ", "Exact McNemar p", "Both pass", "MuJoCo only",
                     "Isaac Sim only", "Both fail"),
                    [(verdict["n_pairs"], _fmt(verdict["agreement"], True), _fmt(verdict["cohen_kappa"]),
                      _fmt(verdict["mcnemar_exact_p"]), verdict["both_pass"], verdict["mujoco_only_pass"],
                      verdict["isaacsim_only_pass"], verdict["both_fail"])])
    lines += [""] + _table(("Metric", "Pairs", "Median Δ MuJoCo − Isaac Sim", "Wilcoxon W", "p",
                             "Vargha–Delaney Â₁₂", "Paired superiority"),
                            [(m["metric"], m["n_pairs"], _fmt(m["median_delta_mujoco_minus_isaacsim"]),
                              _fmt(m["wilcoxon_w"]), _fmt(m["wilcoxon_p"]), _fmt(m["vargha_delaney_a12"]),
                              _fmt(m["paired_superiority"])) for m in metrics])
    lines += ["", "## Recommendation", ""]
    eligible = [rows for rows in by_simulator.values() if rows]
    qualifies = []
    for protocol, label, cost in (("n3", "n = 3", 3), ("adaptive_3_to_5", "adaptive 3→5", None),
                                  ("n5", "n = 5", 5)):
        if eligible and all(_average(rows, f"{protocol}_agreement") >= .95 for rows in eligible):
            mean_cost = cost if cost is not None else _average(results, "adaptive_3_to_5_mean_runs")
            qualifies.append((mean_cost, label))
    if qualifies:
        runs, label = min(qualifies, key=lambda entry: entry[0])
        lines.append(f"For binary verdicts, use **{label}** (mean {runs:.2f} runs). It is the lowest-cost "
                     "candidate reaching 95% majority agreement in every simulator with complete cases.")
    elif results:
        lines.append("Retain **n = 10** for now. None of the candidate protocols reaches 95% majority "
                     "agreement in every simulator with complete cases.")
    else:
        lines.append("Wait for complete ten-repetition cases before choosing a sample size.")
    if results:
        stable = [n for n in (1, 3, 5) if all(
            _average(rows, f"n{n}_arrival_mare_pct") is not None
            and _average(rows, f"n{n}_arrival_mare_pct") <= 10
            and _average(rows, f"n{n}_arrival_coverage") >= .90 for rows in eligible)]
        lines.append(f"For arrival-time summaries, use at least **n = {min(stable)}** "
                     "under the 10% relative-error and 90% coverage thresholds." if stable else
                     "Keep ten repetitions for arrival-time summaries. The smaller fixed budgets did not reach "
                     "both the 10% relative-error and 90% coverage thresholds.")
        if len(eligible) != 2 or len(results) != len(summaries):
            lines.append("This recommendation is provisional while reference groups remain incomplete.")
    lines += ["", "## Threats to validity", "",
              "- The selection covers a small number of routes and couples the G1 with University and the Go2 with Hall. "
              "Keep conclusions conditional on these embodiments, routes and simulator versions.",
              "- The ten-run verdict is an empirical reference. Exact subset agreement measures stability against "
              "that reference. It does not estimate ground truth or transfer to a physical robot.",
              "- PASS is a success, FAIL and wall timeout are scored failures, and harness ERROR is unscored. "
              "A run with no observed arrival contributes to coverage, and the time itself is missing. "
              "Incomplete reference groups are excluded from convergence and pairing.",
              "- Comparisons use matched cases. Wilcoxon tests paired medians and Â₁₂ compares the marginal "
              "case-median distributions (MuJoCo larger than Isaac Sim). Contact ties and small samples limit inference. "
              "DDS scheduling, GPU load and simultaneous execution can affect wall-clock outcomes.", ""]
    return "\n".join(lines)


def _write(path, fields, rows):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fields)
        writer.writeheader()
        writer.writerows(rows)


def analyze(input_path, output):
    groups = defaultdict(list)
    seen = set()
    with input_path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not set((*GROUP, "rep", "status", *METRICS, "contact_violation")) <= set(reader.fieldnames or ()):
            raise ValueError("pilot CSV is missing required columns")
        for row in reader:
            if None in row or None in row.values():
                raise ValueError(f"malformed CSV row {reader.line_num}")
            key = tuple(row[name] for name in GROUP)
            rep = int(row["rep"])
            if rep < 1 or row["status"] not in SCORED | {"ERROR"} or (key, rep) in seen:
                raise ValueError(f"invalid or duplicate repetition on CSV row {reader.line_num}")
            seen.add((key, rep))
            groups[key].append(row)
    summaries, exact, references = [], [], {}
    for key, rows in sorted(groups.items()):
        summaries.append(summarize(key, rows))
        ten = _reference(rows)
        if len(ten) == 10:
            references[key] = ten
            exact.append({**dict(zip(GROUP, key)), **convergence(ten)})
    verdict, metrics = paired(references)
    output.mkdir(parents=True, exist_ok=True)
    summary_fields = list(summarize(("", "", "", ""), []))
    exact_fields = list(GROUP) + list(convergence([{"status": "PASS"}] * 10))
    _write(output / "pilot_case_summary.csv", summary_fields, summaries)
    _write(output / "pilot_convergence.csv", exact_fields, exact)
    _write(output / "pilot_paired_verdict.csv", list(verdict), [verdict])
    _write(output / "pilot_paired_metrics.csv", list(metrics[0]), metrics)
    (output / "pilot_report.md").write_text(report(summaries, exact, verdict, metrics), encoding="utf-8")
    return summaries, exact, verdict, metrics


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=HERE / "results/pilot_runs.csv")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args(argv)
    try:
        summaries, exact, verdict, _ = analyze(args.input, args.output_dir or args.input.parent)
    except (OSError, ValueError, ImportError) as exc:
        parser.error(str(exc))
    print(f"{len(summaries)} groups, {len(exact)} complete references, {verdict['n_pairs']} paired cases")


if __name__ == "__main__":
    main()
