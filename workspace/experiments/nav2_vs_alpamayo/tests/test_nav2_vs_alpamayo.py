import csv
from collections import Counter
from concurrent.futures import CancelledError
from argparse import Namespace
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import math
import os
from pathlib import Path
from statistics import median
import tempfile
import sys
import threading
import unittest
from unittest.mock import Mock, patch

from experiments.nav2_vs_alpamayo import analyze_results, build_suites, run_experiment, trajectory_metrics


class NavigationExperimentTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.root = Path(temp.name)
        cls.suites = cls.root / "suites"
        cls.manifests = build_suites.build(output=cls.suites)

    def test_build_counts_matching_routes_and_radii(self):
        for stage, counts in (("pilot", (15, 15)), ("full", (140, 210))):
            manifest = self.manifests[stage]
            self.assertEqual(len(manifest["cases"]), sum(counts))
            self.assertEqual(manifest["robots"], {"g1": 0.34, "go2": 0.36})
            for env, count in zip(build_suites.ENVIRONMENTS, counts):
                cases = [case for case in manifest["cases"] if case["environment"] == env]
                self.assertEqual(len(cases), count)
                self.assertEqual({case["scenario_id"] for case in cases}, set(build_suites.SCENARIOS))
                self.assertTrue(all(case["validated_radius_m"] == 0.36 for case in cases))
                if stage == "pilot":
                    self.assertEqual({case["max_arrival_s"] for case in cases}, {300.0})
                    routes = Counter((case["start_zone"], case["goal_zone"], case["pilot_stratum"])
                                     for case in cases)
                    self.assertEqual(routes, Counter({(*route, label): 5
                                                     for route, label in build_suites.PILOT_ROUTES[env].items()}))
                    for route in build_suites.PILOT_ROUTES[env]:
                        self.assertEqual({case["scenario_id"] for case in cases
                                          if (case["start_zone"], case["goal_zone"]) == route},
                                         set(build_suites.SCENARIOS))
                else:
                    self.assertTrue(all(case["max_arrival_s"] <= 180 for case in cases))
                suite = json.loads((self.suites / manifest["suites"][env]).read_text())
                self.assertEqual({case["id"] for case in suite["cases"]}, {case["id"] for case in cases})
                exported = {case["id"]: case["objects"] for case in suite["cases"]}
                for case in cases:
                    self.assertEqual([obj["asset"] for obj in exported[case["id"]]],
                                     [obj["asset"] for obj in case["objects"]])
                    self.assertEqual(not exported[case["id"]], case["scenario_id"] == "S0")
                if stage == "pilot":
                    self.assertEqual({case["oracle"]["max_arrival_s"] for case in suite["cases"]}, {300.0})
        self.assertTrue(all(case["feasible_by_robot"] == {"g1": True, "go2": True}
                            for case in self.manifests["full"]["cases"]))
        self.assertEqual(len({obj["asset"] for case in self.manifests["full"]["cases"]
                              for obj in case["objects"]}), 9)

    def test_stratified_pilot_defaults_and_analysis(self):
        manifest = self.manifests["pilot"]
        with patch.object(run_experiment, "run", return_value=0) as run:
            self.assertEqual(run_experiment.main(["--stage", "pilot"]), 0)
        args = run.call_args.args[0]
        self.assertEqual(args.reps, 1)
        self.assertEqual(args.timeout_s, 2400)
        plan = list(run_experiment.configurations(manifest, args))
        self.assertEqual(Counter(config.robot for config in plan), {"g1": 180, "go2": 180})

        root = self.root / "stratified-analysis"
        root.mkdir()
        (root / "manifest.json").write_text(json.dumps(manifest))
        case = manifest["cases"][0]
        args.case_ids = [case["id"]]
        self.assertEqual(len(list(run_experiment.configurations(manifest, args))), 12)
        input_path = root / "runs.csv"
        row = dict(stage="pilot", simulator="isaacsim", robot="go2", approach="alpamayo_pure",
                   environment=case["environment"], scenario_id=case["scenario_id"],
                   case_id=case["id"], rep=1, status="PASS", spl=0.1)
        run_experiment._write_row(input_path, row, run_experiment.FIELDS)
        self.assertEqual(analyze_results.analyze(input_path, root, "pilot"), 1)
        self.assertIn("A single repetition cannot", (root / "pilot_report.md").read_text())
        self.assertEqual(len((root / "pilot_convergence.csv").read_text().splitlines()), 1)

    def test_dry_run_resume_video_and_adaptive(self):
        argv = ["--stage", "full", "--simulators", "mujoco", "isaacsim", "--robots", "go2", "--approaches", "alpamayo_shield",
                "--envs", "hall_mu", "--output-dir", str(self.root / "runs"), "--suites-dir", str(self.suites),
                "--reps", "3", "--adaptive-max-reps", "5", "--video-mode", "first", "--jobs", "1"]
        report = io.StringIO()
        with patch.object(run_experiment, "runtime_for") as runtime, patch.object(run_experiment, "_health"), \
             patch.object(run_experiment.subprocess, "run") as preflight:
            runtime.return_value.command.side_effect = lambda env, *cmd: [*(f"{k}={v}" for k, v in env.items()),
                                                                         *map(str, cmd)]
            dry_stderr = io.StringIO()
            with redirect_stdout(report), redirect_stderr(dry_stderr), patch.object(run_experiment, "execute") as execute:
                self.assertEqual(run_experiment.main([*argv, "--dry-run"]), 0)
                execute.assert_not_called()
            self.assertEqual(dry_stderr.getvalue(), "")
            self.assertEqual(preflight.call_count, 2)
            lines = report.getvalue().splitlines()
            self.assertEqual(len(lines), 210 * (5 * 2 + 1))
            self.assertEqual(sum("--video-path" in line for line in lines), 210)
            self.assertEqual(sum(line.startswith("CONDITIONAL") for line in lines), 840)
            self.assertEqual(sum(line.startswith("REPLAY") for line in lines), 210)
            self.assertEqual(sum("--trace-dir" in line for line in lines), 210)
            native = [line for line in lines if not line.startswith("REPLAY")]
            self.assertTrue(all("RCPT_HALL_PLACES=" in line and "RCPT_MAINFLOOR_PLACES=" in line for line in native))
            self.assertEqual(sum("MUJOCO_GL=egl" in line for line in native), 1050)
            self.assertEqual(sum("RCPT_ISAAC_LIGHT=1" in line for line in native), 1050)
            self.assertFalse((self.root / "runs/full/runs.csv").exists())

            hall = [case for case in self.manifests["full"]["cases"] if case["environment"] == "hall_mu"]
            configs = [run_experiment.Configuration(sim, "go2", "alpamayo_shield", hall[0], index)
                       for index, sim in enumerate(("mujoco", "isaacsim"))]
            root = self.root / "runs/full"
            checkpoint = root / "runs.csv"
            first = dict(zip(run_experiment.KEY_FIELDS, (*configs[0].key, 1)))
            first.update(stage="full", status="PASS", contact_violation="false")
            run_experiment._write_row(checkpoint, first, run_experiment.FIELDS)
            with checkpoint.open("ab") as stream:
                stream.write(b"incomplete last row")
            executed = []

            def fake_execute(config, rep, *args):
                executed.append((config.index, rep))
                row = dict(zip(run_experiment.KEY_FIELDS, (*config.key, rep)))
                row.update(stage="full", status="PASS",
                           contact_violation="true" if config.index == 0 and rep == 3 else "false")
                return row, root / ".fake-test-work"

            progress_output = io.StringIO()
            with patch.object(run_experiment, "configurations", return_value=configs), \
                 patch.object(run_experiment, "execute", side_effect=fake_execute), redirect_stderr(progress_output):
                self.assertEqual(run_experiment.main(argv), 0)
                self.assertEqual(executed, [(0, 2), (0, 3), (0, 4), (0, 5), (1, 1), (1, 2), (1, 3)])
                rows = run_experiment.read_rows(checkpoint)
                self.assertEqual(len(rows), 8)
                self.assertTrue(all(len(key) == 6 for key in rows))
                self.assertIn((*configs[0].key, "1"), rows)
                self.assertIn((*configs[1].key, "1"), rows)
                self.assertEqual(run_experiment.main([*argv, "--resume"]), 0)
                self.assertEqual(len(executed), 7)
            progress = progress_output.getvalue()
            self.assertIn("1/10 (10.0%) · 1 recuperadas", progress)
            self.assertIn("ETA --:--", progress)
            self.assertIn("ejecutando rep02 · mujoco go2 alpamayo_shield", progress)
            self.assertIn("8/8 (100.0%) · 1 recuperadas", progress)
            self.assertIn("ETA 00:00", progress)
            self.assertIn("8/8 (100.0%) · 8 recuperadas", progress)
            self.assertIn("finalizado", progress)

    def test_recover_native_artifacts_before_checkpoint(self):
        root = self.root / "artifacts"
        config = run_experiment.Configuration("isaacsim", "g1", "nav2", self.manifests["pilot"]["cases"][0], 0)
        args = Namespace(stage="pilot", video_mode="first", reps=10, adaptive_max_reps=None, timeout_s=240)
        suite = self.suites / "pilot_suite_g1_mainfloor.json"
        with patch.object(run_experiment, "DOMAIN_LOCKS", self.root / "domains"), \
             patch.object(run_experiment, "_stop_descendants"), patch.object(run_experiment, "_run_worker") as worker:
            _, work, video, _, _ = run_experiment.command_for(config, 1, root, Mock(), {}, suite, args)
            native = work / "native/finished"
            native.mkdir(parents=True)
            case_id = config.case["id"]
            video.parent.mkdir(parents=True)
            video.write_bytes(b"fixture video")
            (native / "results.csv").write_text(f"case_id,status,video_path\n{case_id},TIMEOUT,{video}\n")
            for kind, file, contents in (
                ("trajectories", f"{case_id}.csv", "sim_time_s,x_m,y_m,yaw_rad\n0,0,0,0\n"),
                ("logs", f"{case_id}.log", "native log\n"),
            ):
                target = native / kind / file
                target.parent.mkdir()
                target.write_text(contents)
            (work / "engine").mkdir()
            (work / "engine/isaac.log").write_text("engine log\n")
            row, _ = run_experiment.execute(config, 1, root, Mock(), {}, suite, args)
            worker.assert_not_called()
        self.assertEqual(row["status"], "TIMEOUT")
        self.assertEqual(row["spl"], 0)
        self.assertEqual((root / row["log_path"]).read_text(), "native log\nengine log\n")
        self.assertEqual((root / row["video_path"]).read_bytes(), b"fixture video")
        self.assertIn("0,0,0,0", (root / row["trajectory_path"]).read_text())

    def test_legacy_checkpoint_keeps_isaac_results(self):
        path = self.root / "legacy.csv"
        legacy = tuple(field for field in run_experiment.FIELDS if field != "simulator")
        row = dict(stage="pilot", robot="go2", approach="nav2", environment="hall_mu", case_id="test", rep=1)
        run_experiment._write_row(path, row, legacy)
        key = ("isaacsim", "go2", "nav2", "hall_mu", "test", "1")
        self.assertIn(key, run_experiment.read_rows(path))
        run_experiment._upgrade_csv(path)
        self.assertFalse(run_experiment._legacy_csv(path))
        self.assertIn(key, run_experiment.read_rows(path))

    def test_mujoco_video_error_does_not_change_navigation_status(self):
        root = self.root / "mujoco-video"
        config = run_experiment.Configuration("mujoco", "go2", "nav2", self.manifests["pilot"]["cases"][-1], 0)
        args = Namespace(stage="pilot", video_mode="first", reps=10, adaptive_max_reps=None, timeout_s=240)
        suite = self.suites / "pilot_suite_hall_mu.json"
        with patch.object(run_experiment, "DOMAIN_LOCKS", self.root / "domains"), \
             patch.object(run_experiment, "_stop_descendants"), patch.object(run_experiment, "_run_worker") as worker:
            _, work, _, _, _ = run_experiment.command_for(config, 1, root, Mock(), {}, suite, args)
            native = work / "native/finished"
            native.mkdir(parents=True)
            (native / "results.csv").write_text(f"case_id,status\n{config.case['id']},PASS\n")
            row, _ = run_experiment.execute(config, 1, root, Mock(), {}, suite, args)
            worker.assert_not_called()
        self.assertEqual(row["status"], "PASS")
        self.assertEqual(row["video_error"], "no simulator state was recorded")
        self.assertTrue(row["trajectory_path"].startswith("trajectories/mujoco/go2/"))

    def test_health_model_mismatch_blocks_execution(self):
        with patch.object(run_experiment, "urlopen", return_value=io.StringIO(
                '{"status":"ok","model":"different-model"}')):
            with self.assertRaisesRegex(RuntimeError, "health check failed"):
                run_experiment._health("http://127.0.0.1:8090", run_experiment.MODEL)

    def test_trajectory_rotated_obb_between_samples_and_smoothness(self):
        folder = self.root / "trajectory"
        folder.mkdir()
        path = folder / "test.csv"
        c = math.sqrt(0.5)
        with path.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(trajectory_metrics.TRAJECTORY_FIELDS)
            for i, x in enumerate((-2, 2, 6, 10, 14, 18)):
                y = 0.75
                writer.writerow((i * 0.1, c * (x - y), c * (x + y), 0.2 * i))
        obstacle = {"id": "stool", "x_m": 0, "y_m": 0, "width_m": 2, "depth_m": 1, "yaw_deg": 45}
        start = (c * (-2 - 0.75), c * (-2 + 0.75))
        goal = (c * (18 - 0.75), c * (18 + 0.75))
        row = trajectory_metrics.compute(path, start=start, goal=goal, estimated_route_m=15.0,
                                         succeeded=True, robot_radius_m=0.36, objects=[obstacle])
        self.assertAlmostEqual(row["min_object_dist_m"], -0.11)
        self.assertAlmostEqual(row["min_object_dist_sim_s"], 0.025)
        self.assertEqual(row["closest_object_id"], "stool")
        self.assertEqual(row["near_miss_steps"], 0)  # near-miss counts use the 10 Hz grid
        self.assertAlmostEqual(row["path_length_m"], 20)
        self.assertAlmostEqual(row["spl"], 0.75)
        self.assertAlmostEqual(row["progress_ratio"], 1)
        self.assertAlmostEqual(row["rms_angular_vel_rps"], 2)
        self.assertAlmostEqual(row["heading_oscillation_rad"], 1)
        self.assertAlmostEqual(row["rms_linear_acc_mps2"], 0)
        self.assertAlmostEqual(row["max_planar_jerk_mps3"], 0)
        self.assertAlmostEqual(row["stuck_ratio"], 0)
        clean = trajectory_metrics.compute(path, start=start, goal=goal, estimated_route_m=20,
                                           succeeded=False, robot_radius_m=0.34, objects=[])
        self.assertEqual(clean["spl"], 0)
        self.assertIsNone(clean["min_object_dist_m"])

    def test_full_recomputes_from_saved_trajectory(self):
        root = self.root / "recompute"
        root.mkdir()
        case = self.manifests["full"]["cases"][0]
        path = root / "runs.csv"
        trajectory = root / "trajectory.csv"
        start = case["start_pose"]
        goal = case["goal_pose"]
        with trajectory.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(trajectory_metrics.TRAJECTORY_FIELDS)
            writer.writerow((0, start["x_m"], start["y_m"], 0))
            writer.writerow((1, goal["x_m"], goal["y_m"], 0))
        (root / "manifest.json").write_text(json.dumps({"cases": [case]}))
        run_experiment._write_row(path, dict(stage="full", simulator="isaacsim", robot="g1", approach="nav2",
                                            environment=case["environment"], scenario_id=case["scenario_id"],
                                            case_id=case["id"], rep=1, status="PASS", spl=0.1,
                                            trajectory_path=trajectory.name), run_experiment.FIELDS)
        original = path.read_bytes()
        analyze_results.analyze(path, root, "full", recompute=True)
        with (root / "summary_overall.csv").open(newline="") as stream:
            row = next(row for row in csv.DictReader(stream) if row["robot"] == "g1")
        distance = math.dist((start["x_m"], start["y_m"]), (goal["x_m"], goal["y_m"]))
        optimal = case["estimated_route_m"]
        self.assertAlmostEqual(float(row["spl_median"]), optimal / max(optimal, distance))
        self.assertEqual(original, path.read_bytes())

    def test_analysis_exact_and_paired(self):
        rows = [dict(status="PASS" if rep <= 6 else "FAIL", contact_violation="false",
                     arrival_sim_s=str(rep), rms_planar_jerk_mps3="2") for rep in range(1, 11)]
        exact = analyze_results.convergence(rows)
        self.assertAlmostEqual(exact["n1_agreement"], 0.6)
        self.assertAlmostEqual(exact["n3_agreement"], 80 / 120)
        self.assertAlmostEqual(exact["n5_agreement"], 186 / 252)
        self.assertAlmostEqual(exact["adaptive_3_to_5_agreement"], 186 / 252)
        self.assertAlmostEqual(exact["adaptive_3_to_5_mean_runs"], 4.6)
        self.assertAlmostEqual(exact["n1_arrival_sim_s_mare_pct"],
                               sum(abs(i - median(range(1, 11))) for i in range(1, 11)) * 100 / 55)
        self.assertEqual(exact["adaptive_3_to_5_rms_planar_jerk_mps3_mare_pct"], 0)

        for stage in ("pilot", "full"):
            root = self.root / f"analysis-{stage}"
            root.mkdir()
            path = root / "runs.csv"
            for sim in ("mujoco", "isaacsim"):
                for robot in ("g1", "go2"):
                    for approach, num_pass in (("nav2", 10), ("alpamayo_pure", 4), ("alpamayo_shield", 7)):
                        if sim == "mujoco" and approach == "alpamayo_pure":
                            num_pass = 6
                        for rep in range(1, 11):
                            row = dict(stage=stage, simulator=sim, robot=robot, approach=approach, environment="hall_mu",
                                       scenario_id="S1", case_id="shared", rep=rep,
                                       status="PASS" if rep <= num_pass else "FAIL",
                                       contact_violation="true" if approach == "alpamayo_pure" else "false",
                                       arrival_sim_s=20 - num_pass, spl=num_pass / 10, rms_planar_jerk_mps3=rep)
                            run_experiment._write_row(path, row, run_experiment.FIELDS)
            self.assertEqual(analyze_results.analyze(path, root, stage), 120)
            if stage == "pilot":
                self.assertTrue((root / "pilot_report.md").is_file())
                with (root / "pilot_case_summary.csv").open(newline="") as stream:
                    summaries = list(csv.DictReader(stream))
                self.assertEqual(len(summaries), 12)
                self.assertEqual({row["simulator"] for row in summaries}, {"mujoco", "isaacsim"})
                self.assertEqual({row["is_flaky"] for row in summaries}, {"True", "False"})
                self.assertIn("adaptive_3_to_5_agreement", (root / "pilot_convergence.csv").read_text())
            else:
                for name in ("summary_overall.csv", "summary_by_scenario.csv", "summary_by_env.csv", "report.md"):
                    self.assertTrue((root / name).is_file())
                with (root / "paired_comparisons.csv").open(newline="") as stream:
                    paired = {(row["simulator"], row["robot"], row["approach_a"], row["approach_b"], row["metric"]): row
                              for row in csv.DictReader(stream)}
                success = paired["isaacsim", "all", "nav2", "alpamayo_pure", "success"]
                arrival = paired["isaacsim", "all", "nav2", "alpamayo_pure", "arrival_sim_s"]
                self.assertEqual(success["n_pairs"], "2")
                self.assertEqual(success["a_only"], "2")
                self.assertAlmostEqual(float(success["p_value"]), 0.5)
                self.assertEqual(arrival["a12"], "0.0")
                self.assertEqual(arrival["paired_median_difference"], "-6.0")
                cross = paired["both", "g1", "alpamayo_pure", "alpamayo_pure", "success"]
                self.assertEqual((cross["simulator_a"], cross["simulator_b"]), ("mujoco", "isaacsim"))
                self.assertEqual((cross["agreement"], cross["cohens_kappa"], cross["p_value"]), ("0.0", "0.0", "1.0"))
                continuous = paired["both", "go2", "alpamayo_pure", "alpamayo_pure", "arrival_sim_s"]
                self.assertEqual((continuous["a12"], continuous["paired_median_difference"]), ("0.0", "-2.0"))
                self.assertIn("mujoco / alpamayo_pure", (root / "report.md").read_text())

    def test_fidelity_low_and_high_integration(self):
        out_dir = self.root / "fidelity-runs"
        argv = [
            "--stage", "pilot", "--simulators", "mujoco", "isaacsim",
            "--robots", "g1", "go2", "--approaches", "nav2",
            "--envs", "g1_mainfloor", "hall_mu",
            "--fidelity", "high", "--reps", "2", "--video-mode", "none",
            "--output-dir", str(out_dir), "--suites-dir", str(self.suites), "--jobs", "1",
        ]
        report = io.StringIO()
        with patch.object(run_experiment, "runtime_for") as runtime, \
             patch.object(run_experiment.subprocess, "run"):
            runtime.return_value.command.side_effect = lambda env, *cmd: [
                *(f"{k}={v}" for k, v in env.items()), *map(str, cmd),
            ]
            with redirect_stdout(report), patch.object(run_experiment, "execute"):
                self.assertEqual(run_experiment.main([*argv, "--dry-run"]), 0)
            lines = report.getvalue().splitlines()
            self.assertTrue(any("--sensor-seed 0" in line for line in lines))
            self.assertTrue(any("--sensor-seed 1" in line for line in lines))
            cfg_dir = out_dir / "pilot/.configs"
            for robot in ("g1", "go2"):
                cfg = json.loads((cfg_dir / f"{robot}_nav2.json").read_text())
                self.assertEqual(cfg["robot"], robot)
                self.assertEqual(cfg["fidelity"], "high")
                self.assertNotIn("localization_backend", cfg)

        # Verify fidelity artifacts are preserved before work cleanup and incompatible fidelity levels cannot mix.
        root = out_dir / "pilot"
        (root / "fidelity.json").write_text(json.dumps({"fidelity": "high", "fidelity_config": ""}))
        with patch.object(run_experiment, "runtime_for"), patch.object(run_experiment.subprocess, "run"), \
             redirect_stderr(io.StringIO()):
            self.assertEqual(run_experiment.main([
                "--stage", "pilot", "--simulators", "mujoco", "--robots", "go2", "--approaches", "nav2",
                "--envs", "hall_mu", "--fidelity", "low", "--output-dir", str(out_dir),
                "--suites-dir", str(self.suites), "--dry-run",
            ]), 2)

        sample_case = self.manifests["pilot"]["cases"][0]
        config = run_experiment.Configuration("mujoco", "g1", "nav2", sample_case, 0)
        args = Namespace(stage="pilot", video_mode="none", reps=2, adaptive_max_reps=None, timeout_s=240,
                         fidelity="high", fidelity_config="", record_sensors=False, g1_root=Path("/assets/g1"))
        suite = self.suites / "pilot_suite_g1_mainfloor.json"
        with patch.object(run_experiment, "DOMAIN_LOCKS", self.root / "domains-fid"), \
             patch.object(run_experiment, "_stop_descendants"), patch.object(run_experiment, "_run_worker"):
            _, work, _, _, _ = run_experiment.command_for(config, 2, root, Mock(), {}, suite, args)
            native = work / "native/finished"
            (native / "logs").mkdir(parents=True)
            cid = sample_case["id"]
            (native / "results.csv").write_text(f"case_id,status\n{cid},PASS\n")
            (native / f"logs/{cid}.localization.csv").write_text("sim_time_s,status\n1.0,matched\n")
            (native / f"logs/{cid}.localization.parameters.json").write_text('{"verified": true}\n')
            (native / f"logs/{cid}.simulation.json").write_text('{"fidelity_level": "high"}\n')
            row, _ = run_experiment.execute(config, 2, root, Mock(), {}, suite, args)
        self.assertEqual(row["status"], "PASS")
        saved_dir = root.joinpath("fidelity", *config.key[:-1], f"{cid}_rep02")
        self.assertTrue((saved_dir / "localization.csv").is_file())
        self.assertTrue((saved_dir / "localization.parameters.json").is_file())
        self.assertTrue((saved_dir / "simulation.json").is_file())


class ParallelSchedulingTest(unittest.TestCase):
    def test_schedules_all_available_slots_and_obeys_both_resource_caps(self):
        plan = [
            run_experiment.Configuration(sim, "g1", approach, {"id": f"case-{index}", "environment": "hall_mu"}, index)
            for index, (sim, approach) in enumerate(
                [("mujoco", "nav2")] * 10 + [("mujoco", "alpamayo_pure")] * 4
                + [("isaacsim", "nav2")] * 2 + [("isaacsim", "alpamayo_shield")] * 2
            )
        ]
        counts = Counter()
        peaks = Counter()
        observed = []
        guard = threading.Lock()
        saturated = threading.Event()

        def worker(config, stop):
            resources = ("total", config.simulator) + (("alpamayo",) if config.approach != "nav2" else ())
            with guard:
                counts.update(resources)
                for name in resources:
                    peaks[name] = max(peaks[name], counts[name])
                if counts["total"] == 7:
                    saturated.set()
            saturated.wait(2)
            with guard:
                observed.append(config.index)
                counts.subtract(resources)

        run_experiment._run_parallel(plan, worker, jobs=7, isaac_jobs=1, alpamayo_jobs=2)
        self.assertEqual(sorted(observed), list(range(len(plan))))
        self.assertEqual(peaks["total"], 7)
        self.assertEqual(peaks["isaacsim"], 1)
        self.assertEqual(peaks["alpamayo"], 2)

    def test_configuration_checkpoints_are_unique_under_parallel_resume(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            plan = [run_experiment.Configuration("mujoco", "g1", "nav2",
                                                 {"id": str(i), "environment": "hall_mu"}, i)
                    for i in range(4)]
            args = Namespace(stage="pilot", reps=2, adaptive_max_reps=None)
            rendezvous = threading.Barrier(len(plan))
            seen = []

            def execute(config, rep, *unused):
                if rep == 1:
                    rendezvous.wait(timeout=3)
                seen.append((*config.key, str(rep)))
                row = dict(zip(run_experiment.KEY_FIELDS, (*config.key, rep)))
                row.update(stage="pilot", status="PASS", contact_violation="false")
                return row, root / "temporary-worker"

            def worker(config, stop):
                run_experiment._run_configuration(config, root, None, {}, None, args, progress, stop)

            with patch.object(run_experiment, "execute", side_effect=execute), redirect_stderr(io.StringIO()):
                progress = run_experiment.RunProgress("pilot", plan, args, {})
                run_experiment._run_parallel(plan, worker, 4, 1, 2)
                saved = run_experiment.read_rows(root / "runs.csv")
                self.assertEqual(set(saved), set(seen))
                self.assertEqual(len(saved), 8)
                run_experiment._run_parallel(plan, worker, 4, 1, 2)
                self.assertEqual(len(seen), 8)

    def test_stop_cancels_worker_and_cleans_up_process(self):
        stop = threading.Event()
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "worker.log"
            token = f"parallel-test-{os.getpid()}"
            started = threading.Event()

            def worker():
                command = ["env", f"RCPT_PILOT_RUN_TOKEN={token}", sys.executable, "-u", "-c",
                           "import time; print('started'); time.sleep(20)"]
                with self.assertRaises(CancelledError):
                    run_experiment._run_worker(command, log, token, 25, grace=1, stop=stop)
                started.set()

            thread = threading.Thread(target=worker, daemon=True)
            thread.start()
            for _ in range(30):
                if log.is_file() and "started" in log.read_text():
                    break
                threading.Event().wait(0.1)
            else:
                stop.set()
                self.fail("worker subprocess did not start")
            stop.set()
            thread.join(5)
            self.assertTrue(started.is_set())

    def test_auto_parallelism_from_hardware_resources(self):
        base = dict(simulators=("mujoco", "isaacsim"), approaches=("nav2", "alpamayo_pure", "alpamayo_shield"),
                    jobs="auto", isaacsim_jobs="auto", alpamayo_jobs="auto")
        # 24 CPU, 124 GiB RAM, 16 GiB VRAM with Alpamayo + both simulators -> 8 jobs, 1 Isaac Sim (OOM-safe), 3 Alpamayo
        jobs, isaac, alpa, _ = run_experiment.resolve_parallelism(Namespace(**base), resources=(24, 124.0, 16.0))
        self.assertEqual((jobs, isaac, alpa), (8, 1, 3))
        # Nav2-only on 16 GiB VRAM -> 2 concurrent Isaac Sim workers fit cleanly
        nav_only = dict(base, approaches=("nav2",))
        jobs, isaac, alpa, _ = run_experiment.resolve_parallelism(Namespace(**nav_only), resources=(24, 124.0, 16.0))
        self.assertEqual((jobs, isaac), (8, 2))
        # Isaac-only on 16 GiB with Alpamayo -> capped to 1 Isaac Sim worker
        isaac_only = dict(base, simulators=("isaacsim",))
        jobs, isaac, alpa, _ = run_experiment.resolve_parallelism(Namespace(**isaac_only), resources=(24, 124.0, 16.0))
        self.assertEqual((jobs, isaac, alpa), (1, 1, 1))
        # Explicit overrides respected
        manual = dict(base, jobs=6, isaacsim_jobs=2, alpamayo_jobs=4)
        jobs, isaac, alpa, _ = run_experiment.resolve_parallelism(Namespace(**manual), resources=(24, 124.0, 16.0))
        self.assertEqual((jobs, isaac, alpa), (6, 2, 4))

    def test_video_mode_outcome_keeps_one_pass_and_one_fail_or_one_if_uniform(self):
        sample_case = {
            "id": "g1-S0-lounge-to-toilets",
            "environment": "g1_mainfloor",
            "scenario_id": "S0",
            "estimated_route_m": 20.0,
            "start_pose": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0},
            "goal_pose": {"x_m": 20.0, "y_m": 0.0, "yaw_deg": 0.0},
            "objects": [],
        }
        with tempfile.TemporaryDirectory() as tmp:
            base_dir = Path(tmp)
            domains = base_dir / "domains"
            suite = base_dir / "suite.json"
            suite.write_text("{}")

            # 1) MuJoCo: all PASS -> renders only rep 1 (1 video total, zero extra renders!)
            root = base_dir / "video-outcome-mj-uniform"
            config = run_experiment.Configuration("mujoco", "g1", "nav2", sample_case, 0)
            args = Namespace(stage="pilot", video_mode="outcome", reps=4, adaptive_max_reps=None,
                             timeout_s=240, g1_root=Path("/tmp"))
            render_calls = []

            def fake_render(runtime, work, target_video, timeout, stop=None):
                render_calls.append(target_video.name)
                target_video.parent.mkdir(parents=True, exist_ok=True)
                target_video.write_bytes(b"mp4-data")
                return True, ""

            rows = {}
            with patch.object(run_experiment, "DOMAIN_LOCKS", domains), \
                 patch.object(run_experiment, "_stop_descendants"), \
                 patch.object(run_experiment, "_run_worker"), \
                 patch.object(run_experiment, "_render_mujoco", side_effect=fake_render):
                for rep in range(1, 5):
                    _, work, _, _, _ = run_experiment.command_for(config, rep, root, Mock(), {}, suite, args)
                    native = work / "native/finished"
                    native.mkdir(parents=True, exist_ok=True)
                    (native / "results.csv").write_text(f"case_id,status\n{config.case['id']},PASS\n")
                    buckets = run_experiment.recorded_video_buckets(config, rows)
                    row, _ = run_experiment.execute(config, rep, root, Mock(), {}, suite, args, recorded_buckets=buckets)
                    rows[(*config.key, str(rep))] = row
            self.assertEqual(len(render_calls), 1)
            self.assertTrue(render_calls[0].endswith("_rep01_pass.mp4"))
            saved = [r["video_path"] for r in rows.values() if r["video_path"]]
            self.assertEqual(len(saved), 1)

            # 2) Isaac Sim: rep1=PASS, rep2=PASS (discarded!), rep3=FAIL (kept!), rep4=PASS (video not even requested!)
            root2 = base_dir / "video-outcome-isaac-mixed"
            config2 = run_experiment.Configuration("isaacsim", "g1", "nav2", sample_case, 1)
            statuses = {1: "PASS", 2: "PASS", 3: "FAIL", 4: "PASS"}
            requested_video = {}
            rows2 = {}
            with patch.object(run_experiment, "DOMAIN_LOCKS", domains), \
                 patch.object(run_experiment, "_stop_descendants"), \
                 patch.object(run_experiment, "_run_worker"):
                for rep in range(1, 5):
                    buckets = run_experiment.recorded_video_buckets(config2, rows2)
                    want = run_experiment._should_record_video("outcome", rep, buckets)
                    requested_video[rep] = want
                    _, work, video, _, _ = run_experiment.command_for(
                        config2, rep, root2, Mock(), {}, suite, args, record_video=want
                    )
                    native = work / "native/finished"
                    native.mkdir(parents=True, exist_ok=True)
                    if video is not None:
                        video.parent.mkdir(parents=True, exist_ok=True)
                        video.write_bytes(f"vid-{rep}".encode())
                        (native / "results.csv").write_text(
                            f"case_id,status,video_path\n{config2.case['id']},{statuses[rep]},{video}\n"
                        )
                    else:
                        (native / "results.csv").write_text(f"case_id,status\n{config2.case['id']},{statuses[rep]}\n")
                    row, _ = run_experiment.execute(config2, rep, root2, Mock(), {}, suite, args, recorded_buckets=buckets)
                    rows2[(*config2.key, str(rep))] = row
            self.assertEqual(requested_video, {1: True, 2: True, 3: True, 4: False})
            saved2 = sorted(r["video_path"] for r in rows2.values() if r["video_path"])
            self.assertEqual(len(saved2), 2)
            self.assertTrue(any(p.endswith("_rep01_pass.mp4") for p in saved2))
            self.assertTrue(any(p.endswith("_rep03_fail.mp4") for p in saved2))
            disk_mp4s = sorted(p.name for p in (root2 / "videos").rglob("*.mp4"))
            self.assertEqual(len(disk_mp4s), 2)


if __name__ == "__main__":
    unittest.main()
