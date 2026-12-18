import csv
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import io
from contextlib import redirect_stdout

from experiments.nondeterminism_pilot import analyze_pilot, build_pilot_suite, run_pilot


class PilotTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def test_build_default_and_explicit_routes(self):
        output = self.root / "output"
        manifest = build_pilot_suite.build(output=output)
        self.assertEqual(len(manifest["cases"]), 10)
        for env in build_pilot_suite.ENVIRONMENTS:
            cases = [c for c in manifest["cases"] if c["environment"] == env]
            self.assertEqual([c["scenario_id"] for c in cases], list(build_pilot_suite.SCENARIOS))
            self.assertTrue(all(c["feasible"] for c in cases))
            self.assertEqual(len({(c["start_zone"], c["goal_zone"]) for c in cases}), 1)
            self.assertGreaterEqual(cases[0]["route_features"]["num_turns"], 2)
            suite = json.loads((output / manifest["suites"][env]).read_text())
            self.assertEqual([c["id"] for c in suite["cases"]], [c["id"] for c in cases])
        explicit = build_pilot_suite.build(output=output, route_ids=["hall_mu:rear_entry->reception"])
        self.assertEqual((explicit["routes"][1]["start"], explicit["routes"][1]["goal"]),
                         ("rear_entry", "reception"))

    def test_dry_run_resume_and_durable_rows(self):
        manifest_dir = self.root / "output"
        manifest = build_pilot_suite.build(output=manifest_dir)
        results = self.root / "results"
        args = ["--manifest", str(manifest_dir / "pilot_manifest.json"),
                "--output-dir", str(results), "--simulators", "isaacsim", "--reps", "2"]
        runtime = run_pilot.Runtime("rcpt_isaacsim", Path("/env"), Path("/overlay"), Path("/setup"), "/source")
        csv_path = results / "pilot_runs.csv"
        first = sorted(manifest["cases"], key=lambda c: (c["environment"], c["id"]))[0]
        results.mkdir()
        run_pilot._write_row(csv_path, dict(simulator="isaacsim", environment=first["environment"],
                                          case_id=first["id"], rep=1, status="PASS"))
        original = csv_path.read_text()

        with patch.object(run_pilot, "runtime_for", return_value=runtime), \
                patch.object(run_pilot.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as preflight, \
                patch.object(run_pilot, "execute") as execute, redirect_stdout(io.StringIO()) as stdout:
            self.assertEqual(run_pilot.main([*args, "--dry-run"]), 0)
            preflight.assert_called_once()
            execute.assert_not_called()
            self.assertIn("19 planned, 1 already recorded", stdout.getvalue())
            self.assertIn("rcpt_isaacsim.suite_runner", stdout.getvalue())
            self.assertEqual(csv_path.read_text(), original)

        with patch.object(run_pilot, "runtime_for", return_value=runtime), \
                patch.object(run_pilot.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)), \
                patch.object(run_pilot, "execute", side_effect=lambda r, *_: dict(
                    zip(run_pilot.KEY_FIELDS, r.key), status="ERROR")) as execute, redirect_stdout(io.StringIO()):
            self.assertEqual(run_pilot.main(args), 0)
            self.assertEqual(execute.call_count, 19)
            self.assertEqual(run_pilot.main([*args, "--resume"]), 0)
            self.assertEqual(execute.call_count, 19)
        self.assertEqual(len(run_pilot._rows(csv_path)), 20)
        with csv_path.open("a") as stream:
            stream.write("interrupted,last,")
        self.assertEqual(len(run_pilot._rows(csv_path, recover=True)), 20)

    def test_statistics_exact_and_paired(self):
        source = self.root / "pilot_runs.csv"
        for sim in run_pilot.SIMULATORS:
            for case_id in ("clean", "flaky", "tie"):
                for rep in range(1, 11):
                    passes = {"clean": 10, "flaky": 7 if sim == "mujoco" else 3, "tie": 5}[case_id]
                    run_pilot._write_row(source, dict(
                        simulator=sim, environment="hall_mu", scenario_id="S0", case_id=case_id, rep=rep,
                        status="PASS" if rep <= passes else "FAIL",
                        arrival_sim_s=20 if sim == "mujoco" else 10,
                        xy_error_m=0.1, contact_steps=0 if sim == "mujoco" else 2,
                        contact_violation=sim == "isaacsim"))
        result = self.root / "analysis"
        groups, exact, verdict, metrics = analyze_pilot.analyze(source, result)
        self.assertEqual(len(groups), 6)
        self.assertEqual(sum(r["is_flaky"] for r in groups), 4)
        flaky = next(r for r in exact if r["simulator"] == "mujoco" and r["case_id"] == "flaky")
        self.assertAlmostEqual(flaky["n1_agreement"], .7)
        self.assertAlmostEqual(flaky["n3_agreement"], 98 / 120)
        self.assertAlmostEqual(flaky["n5_agreement"], 231 / 252)
        self.assertEqual(flaky["n7_agreement"], 1)
        self.assertAlmostEqual(flaky["adaptive_3_to_5_agreement"], 110 / 120)
        self.assertAlmostEqual(flaky["adaptive_3_to_5_mean_runs"], 4.4)
        self.assertEqual(flaky["n1_arrival_mare_pct"], 0)
        self.assertEqual(verdict["n_pairs"], 3)
        self.assertAlmostEqual(verdict["agreement"], 2 / 3)
        self.assertAlmostEqual(verdict["cohen_kappa"], 0.4)
        self.assertEqual(verdict["mcnemar_exact_p"], 1)
        self.assertEqual(metrics[0]["median_delta_mujoco_minus_isaacsim"], 10)
        self.assertEqual(metrics[0]["wilcoxon_p"], .25)
        self.assertEqual(metrics[0]["vargha_delaney_a12"], 1)
        self.assertEqual(metrics[1]["vargha_delaney_a12"], 0)
        with (result / "pilot_case_summary.csv").open(newline="") as stream:
            self.assertEqual(len(list(csv.DictReader(stream))), 6)
        text = (result / "pilot_report.md").read_text()
        self.assertIn("Recommendation", text)
        self.assertIn("Threats to validity", text)

    def test_arrival_missing_and_tied_reference(self):
        rows = [dict(status="PASS", arrival_sim_s="10" if i == 0 else "") for i in range(5)]
        rows += [dict(status="TIMEOUT", arrival_sim_s="") for _ in range(5)]
        exact = analyze_pilot.convergence(rows)
        self.assertTrue(exact["reference_tie"])
        self.assertFalse(exact["reference_pass"])
        self.assertEqual(exact["n3_arrival_coverage"], .3)
        self.assertEqual(exact["n5_arrival_mare_pct"], 0)
        separated = [dict(status="PASS", arrival_sim_s=str(10 if i < 5 else 20)) for i in range(10)]
        exact = analyze_pilot.convergence(separated)
        self.assertEqual(exact["reference_arrival_median_s"], 15)
        for size in (1, 3, 5):
            self.assertAlmostEqual(exact[f"n{size}_arrival_mare_pct"], 100 / 3)
