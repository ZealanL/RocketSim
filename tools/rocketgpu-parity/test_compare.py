#!/usr/bin/env python3
"""Self-tests for the exact-bit trace comparator."""

import argparse
import contextlib
import io
import json
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import compare


SCHEMA = """# RGPARITY-TRACE 1
schema ball pos.x f32
schema car pos.x f32
end_schema
"""

SUMMARY_SCHEMA = """# RGPARITY-TRACE 1
schema ball pos.x f32
schema ball boost f32
schema car pos.x f32
schema car boost f32
end_schema
"""


def write_trace(path: Path, ball_bits: str, car_bits: str = "0x00000000") -> None:
    path.write_text(
        SCHEMA
        + f"record 0 ball -1 {ball_bits}\n"
        + f"record 0 car 0 {car_bits}\n",
        encoding="utf-8",
    )


def scenario_fixture(
    root: Path,
    names: tuple[str, ...],
    checks: tuple[compare.TraceCheck, ...] = (),
    ticks: int = 0,
    cars: int = 1,
    exercises_mesh_contact: bool = False,
) -> list[tuple[compare.Scenario, Path]]:
    written = []
    for name in names:
        scenario_path = root / f"{name}.rgp"
        scenario_path.write_bytes(b"scenario")
        scenario = compare.Scenario(
            name=name,
            mode=0,
            ticks=ticks,
            no_ball_rot=0,
            ball=compare.BallInput(),
            cars=[
                compare.CarSpec(team=0, state=compare.grounded_state())
                for _ in range(cars)
            ],
            controls=lambda tick, index: compare.Controls(),
            checks=checks,
            exercises_mesh_contact=exercises_mesh_contact,
        )
        written.append((scenario, scenario_path))
    return written


def fake_worker(fail: set[Path] | None = None, ball_bits: str = "0x3f800000"):
    """Mock the worker subprocess. Record executables and write valid traces."""
    calls: list[Path] = []
    failed = fail or set()

    def run(command, **kwargs):
        executable = Path(command[0])
        trace_path = Path(command[command.index("--trace") + 1])
        calls.append(executable)
        if executable in failed:
            return SimpleNamespace(
                returncode=1, stdout="worker stdout\n", stderr="worker stderr\n"
            )
        write_trace(trace_path, ball_bits)
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    return run, calls


def summary_run(
    name: str,
    stepped: dict[str, dict[str, int]] | None = None,
    *,
    ok: bool = True,
    error: str | None = None,
    comparison_error: str | None = None,
    comparison_missing: bool = False,
) -> compare.ScenarioRun:
    """Build one run for the car stepped-tick score."""
    comparison = None
    if not comparison_missing:
        comparison = compare.Comparison(
            reference_path=Path(f"{name}.reference.trace"),
            candidate_path=Path(f"{name}.candidate.trace"),
            ok=ok,
            stepped_physical_by_entity=stepped or {},
            error=comparison_error,
        )
    return compare.ScenarioRun(
        name=name,
        scenario_path=Path(f"{name}.rgp"),
        reference_trace=Path(f"{name}.reference.trace"),
        candidate_trace=Path(f"{name}.candidate.trace"),
        comparison=comparison,
        error=error,
    )


class CompareTests(unittest.TestCase):
    def test_tick0_and_stepping_are_separate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            reference.write_text(
                SUMMARY_SCHEMA
                + "record 0 ball -1 0x3f800000 0x00000000\n"
                + "record 0 car 0 0x3f800000 0x00000000\n"
                + "record 1 ball -1 0x3f800000 0x3f800000\n"
                + "record 1 car 0 0x3f800000 0x00000000\n",
                encoding="utf-8",
            )
            candidate.write_text(
                SUMMARY_SCHEMA
                + "record 0 ball -1 0x3f800000 0x00000000\n"
                + "record 0 car 0 0x3f800000 0x00000000\n"
                + "record 1 ball -1 0x3f800000 0x00000001\n"
                + "record 1 car 0 0x3f800000 0x00000000\n",
                encoding="utf-8",
            )
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertEqual(result.tick0_exact, 2)
            self.assertEqual(result.tick0_records, 2)
            self.assertEqual(result.stepping_exact, 1)
            self.assertEqual(result.stepping_records, 2)
            self.assertEqual(result.physical_exact, 4)
            self.assertEqual(result.physical_records, 4)
            self.assertEqual(result.whole_records_exact, 3)
            # The stepped boost mismatch is not a physical field. Each body
            # still has an exact stepped physical tick. Tick 0 is excluded.
            self.assertEqual(
                result.stepped_physical_by_entity,
                {"ball": {"exact": 1, "total": 1}, "car": {"exact": 1, "total": 1}},
            )
            assert result.first is not None
            self.assertEqual(result.first.tick, 1)
            self.assertEqual(result.first.field_name, "boost")

    def test_tick0_import_mismatch_is_reported(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            reference.write_text(
                SUMMARY_SCHEMA
                + "record 0 ball -1 0x00000000 0x00000000\n"
                + "record 0 car 0 0x00000000 0x00000000\n",
                encoding="utf-8",
            )
            candidate.write_text(
                SUMMARY_SCHEMA
                + "record 0 ball -1 0x80000000 0x00000000\n"
                + "record 0 car 0 0x00000000 0x00000000\n",
                encoding="utf-8",
            )
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertEqual(result.tick0_exact, 1)
            self.assertEqual(result.tick0_records, 2)
            self.assertEqual(result.stepping_records, 0)
            # The import difference is visible in the all-tick physical
            # summary and absent from the stepped summary.
            self.assertEqual(
                result.physical_by_entity,
                {"ball": {"exact": 0, "total": 1}, "car": {"exact": 1, "total": 1}},
            )
            self.assertEqual(result.stepped_physical_by_entity, {})
            assert result.tick0_first is not None
            self.assertEqual(result.tick0_first.field_name, "pos.x")

    def test_identical_bits(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            write_trace(reference, "0x3f800000")
            write_trace(candidate, "0x3f800000")
            result = compare.compare_traces(reference, candidate)
            self.assertTrue(result.ok)
            self.assertIsNone(result.first)

    def test_signed_zero_differs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            reference.write_text(
                SCHEMA
                + "record 0 ball -1 0x00000000\n"
                + "record 0 car 0 0x00000000\n"
                + "record 1 ball -1 0x00000000\n"
                + "record 1 car 0 0x00000000\n",
                encoding="utf-8",
            )
            candidate.write_text(
                SCHEMA
                + "record 0 ball -1 0x80000000\n"
                + "record 0 car 0 0x00000000\n"
                + "record 1 ball -1 0x80000000\n"
                + "record 1 car 0 0x00000000\n",
                encoding="utf-8",
            )
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertIsNotNone(result.first)
            assert result.first is not None
            self.assertEqual(result.first.field_name, "pos.x")
            self.assertEqual(result.first.reference, 0x00000000)
            self.assertEqual(result.first.candidate, 0x80000000)
            # Signed zero is a physical mismatch at the stepped tick. The
            # identical tick 0 sign difference is not part of this summary.
            self.assertEqual(
                result.stepped_physical_by_entity,
                {"ball": {"exact": 0, "total": 1}, "car": {"exact": 1, "total": 1}},
            )

    def test_missing_record_is_an_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            write_trace(reference, "0x3f800000")
            candidate.write_text(SCHEMA, encoding="utf-8")
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertIsNotNone(result.error)

    def test_both_traces_omit_same_car_tick(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "truncated.trace"
            write_trace(trace, "0x00000000")
            with trace.open("a", encoding="utf-8") as out:
                out.write("record 1 ball -1 0x00000000\n")
            keys = compare.expected_record_keys(1, 1)
            result = compare.compare_traces(trace, trace, keys)
            self.assertFalse(result.ok)
            self.assertIn("missing=1, extra=0, first key=(1, 'car', 0)", result.error)

    def test_malformed_traces_do_not_pass_even_when_identical(self) -> None:
        cases = (
            (SCHEMA, "missing tick 0"),
            (SCHEMA + "record 0 ball -1 0x100000000\n", "invalid f32 bits"),
            (SCHEMA + "record 0 ball 0 0x00000000\n", "invalid record key"),
            (SCHEMA.replace(" f32", " f16"), "invalid or duplicate schema field"),
        )
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "malformed.trace"
            for text, error in cases:
                with self.subTest(error=error):
                    trace.write_text(text, encoding="utf-8")
                    result = compare.compare_traces(trace, trace)
                    self.assertFalse(result.ok)
                    self.assertIn(error, result.error)

    def test_reference_must_exercise_the_scenario(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp) / "trace"
            write_trace(trace, "0x3f800000")
            check = compare.TraceCheck(0, "ball", -1, "pos.x", lambda value: value < 0, "wall rebound")
            result = compare.compare_traces(trace, trace, reference_checks=[check])
            self.assertFalse(result.ok)
            self.assertIn("wall rebound", result.error)

    def test_schema_mismatch_is_an_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            write_trace(reference, "0x3f800000")
            candidate.write_text(
                "# RGPARITY-TRACE 1\n"
                "schema ball pos.y f32\n"
                "schema car pos.x f32\n"
                "end_schema\n"
                "record 0 ball -1 0x3f800000\n"
                "record 0 car 0 0x00000000\n",
                encoding="utf-8",
            )
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertIsNotNone(result.error)


class ComprehensiveSuiteTests(unittest.TestCase):
    def test_existing_tier_keeps_inputs_and_new_cases_have_valid_checks(self) -> None:
        extended = compare.suite_scenarios(extended=True, comprehensive=False)
        comprehensive = compare.suite_scenarios(extended=False, comprehensive=True)
        self.assertGreater(len(comprehensive), len(extended))
        self.assertEqual(len({s.name for s in comprehensive}), len(comprehensive))

        for i, legacy in enumerate(extended):
            self.assertEqual(legacy.name, comprehensive[i].name)
            self.assertEqual(
                compare.serialize_scenario(legacy, i, 1200),
                compare.serialize_scenario(comprehensive[i], i, 1200),
            )
        for s in comprehensive[len(extended):]:
            with self.subTest(scenario=s.name):
                self.assertTrue(s.checks)
                keys = compare.expected_record_keys(s.ticks, len(s.cars))
                for check in s.checks:
                    self.assertIn((check.tick, check.entity, check.index), keys)
                    self.assertIn(check.field, compare.WORKER_FIELD_TYPES[check.entity])
                header = compare.serialize_scenario(s, 0, 1200)
                magic, version, _, mode = struct.unpack_from("<4I", header)
                self.assertEqual(magic, compare.MAGIC)
                self.assertEqual(version, 2 if s.mode in (0, 1) else 3)
                self.assertEqual(mode, s.mode)

    def test_comprehensive_strict_tier_keeps_87_supported_cases(self) -> None:
        scenarios = compare.suite_scenarios(extended=False, comprehensive=True)
        self.assertEqual(len(scenarios), 87)
        names = {scenario.name for scenario in scenarios}
        self.assertIn("thevoid_tiny_controls_quantized_zero", names)
        self.assertFalse(any(s.mode == compare.mode_cases.SNOWDAY for s in scenarios))
        self.assertFalse(any("snowday" in s.group.lower() for s in scenarios))

    def test_snowday_diagnostics_are_explicit_and_strict(self) -> None:
        supported = compare.suite_scenarios(extended=False, comprehensive=True)
        supported_names = {scenario.name for scenario in supported}
        snowday_names = {
            "snowday_puck_ground_contact",
            "snowday_puck_side_impact",
            "snowday_puck_rolling",
        }
        self.assertTrue(snowday_names.isdisjoint(supported_names))

        diagnostics = compare.suite_scenarios(
            extended=False,
            comprehensive=True,
            snowday_diagnostics=True,
        )
        self.assertEqual(len(diagnostics), 90)
        self.assertEqual(
            {scenario.name for scenario in diagnostics}, supported_names | snowday_names
        )
        for scenario in diagnostics:
            if scenario.name not in snowday_names:
                continue
            self.assertEqual(scenario.mode, compare.mode_cases.SNOWDAY)
            self.assertEqual(scenario.group, compare.SNOWDAY_DIAGNOSTICS_GROUP)
            self.assertTrue(scenario.checks)
            header = compare.serialize_scenario(scenario, 0, 1200)
            magic, version, _, mode = struct.unpack_from("<4I", header)
            self.assertEqual((magic, version, mode), (compare.MAGIC, 3, scenario.mode))
            keys = compare.expected_record_keys(scenario.ticks, len(scenario.cars))
            for check in scenario.checks:
                self.assertIn((check.tick, check.entity, check.index), keys)
                self.assertIn(check.field, compare.WORKER_FIELD_TYPES[check.entity])

        # The diagnostic flag does not relax the status of a mismatched run.
        mismatch = summary_run("snowday_puck_rolling", ok=False)
        self.assertEqual(compare.overall_exit_code([mismatch], False), 1)

    def test_snowday_diagnostics_flag_is_opt_in(self) -> None:
        parser = argparse.ArgumentParser()
        compare.add_suite_arguments(parser)
        self.assertFalse(parser.parse_args([]).snowday_diagnostics)
        self.assertTrue(
            parser.parse_args(["--snowday-diagnostics"]).snowday_diagnostics
        )

        args = SimpleNamespace(
            extended=False, comprehensive=False, snowday_diagnostics=True
        )
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(compare.command_list(args, Path(".")), 0)
        listing = output.getvalue()
        self.assertIn("snowday_puck_rolling", listing)
        self.assertIn("(unsupported)", listing)

    def test_snowday_diagnostics_are_marked_unsupported_in_report(self) -> None:
        scenario = compare.mode_cases.snowday_diagnostics()[0]
        comparison = compare.Comparison(
            reference_path=Path("reference.trace"),
            candidate_path=Path("candidate.trace"),
            ok=False,
            records=4,
            whole_records_exact=3,
        )
        run = compare.ScenarioRun(
            name=scenario.name,
            scenario_path=Path(f"{scenario.name}.rgp"),
            reference_trace=Path("reference.trace"),
            candidate_trace=Path("candidate.trace"),
            comparison=comparison,
            group=compare.SNOWDAY_DIAGNOSTICS_GROUP,
        )
        with tempfile.TemporaryDirectory() as tmp:
            report_path = Path(tmp) / "REPORT.md"
            compare.write_report(
                report_path,
                "test",
                Path("reference-bin"),
                Path("candidate-bin"),
                [scenario],
                [run],
            )
            report = report_path.read_text(encoding="utf-8")
        self.assertIn("## Snowday diagnostics", report)
        self.assertIn("not an accepted result", report)
        self.assertIn(f"| `{scenario.name}` | unsupported |", report)

    def test_comprehensive_refuses_to_skip_or_truncate_cases(self) -> None:
        with self.assertRaisesRegex(SystemExit, "need Soccar collision meshes"):
            compare.selected_scenarios(None, None, True, comprehensive=True)
        with self.assertRaisesRegex(SystemExit, "unknown scenario"):
            compare.selected_scenarios(
                ["snowday_puck_rolling"], None, True, comprehensive=True,
            )
        with self.assertRaisesRegex(SystemExit, "need Soccar collision meshes"):
            compare.selected_scenarios(
                ["snowday_puck_rolling"], None, True, comprehensive=True,
                snowday_diagnostics=True,
            )
        scenarios = compare.selected_scenarios(None, None, False, comprehensive=True)
        longest = max(s.ticks for s in scenarios)
        compare.validate_tick_budget(scenarios, longest, True)
        with self.assertRaisesRegex(SystemExit, "does not truncate"):
            compare.validate_tick_budget(scenarios, longest - 1, True)

    def test_truncated_capture_does_not_replace_a_baseline(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "meshes" / "soccar").mkdir(parents=True)
            out = root / "baseline"
            (out / "reference").mkdir(parents=True)
            manifest = out / "manifest.json"
            manifest.write_text("{}", encoding="utf-8")
            args = SimpleNamespace(
                out=out, force=True, require_soccar=True, scenario=None,
                extended=False, comprehensive=True, max_ticks=1,
            )
            with mock.patch.object(compare, "resolve_paths", return_value={"mesh_dir": root / "meshes"}):
                with self.assertRaisesRegex(SystemExit, "does not truncate"):
                    compare.command_capture(args, root)
            self.assertEqual(manifest.read_text(encoding="utf-8"), "{}")

    def test_worker_run_rejects_fields_missing_from_both_traces(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = scenario_fixture(root, ("fixture",))
            worker, _ = fake_worker()
            with mock.patch.object(compare.subprocess, "run", side_effect=worker), contextlib.redirect_stdout(io.StringIO()):
                [run] = compare.run_scenarios(
                    scenarios, root / "reference", root / "candidate", None,
                    root / "out", 1.0, 1,
                )
            self.assertFalse(run.comparison.ok)
            self.assertIn("worker schema differs", run.comparison.error)


class CarTickScoreTests(unittest.TestCase):
    def test_weighted_car_counts(self) -> None:
        self.assertEqual(
            compare.car_tick_score(
                [
                    summary_run("one", {"car": {"exact": 1, "total": 1}}),
                    summary_run("two", {"car": {"exact": 0, "total": 1}}),
                ],
                {"one", "two"},
            ),
            "50.00% (1/2)",
        )
        self.assertEqual(
            compare.car_tick_score(
                [
                    summary_run("large", {"car": {"exact": 999, "total": 1000}}),
                    summary_run("other", {"car": {"exact": 1, "total": 1000}}),
                ],
                {"large", "other"},
            ),
            "50.00% (1,000/2,000)",
        )

    def test_unrelated_errors_and_results_are_excluded(self) -> None:
        runs = [
            summary_run(
                "named",
                {"car": {"exact": 1, "total": 2}, "ball": {"exact": 0, "total": 5}},
                ok=False,
            ),
            summary_run("worker-failure", {"car": {"exact": 0, "total": 9}}, error="failed"),
            summary_run(
                "trace-failure",
                {"car": {"exact": 0, "total": 9}},
                comparison_error="bad trace",
            ),
            summary_run("other", {"car": {"exact": 0, "total": 100}}, ok=False),
        ]
        self.assertEqual(compare.car_tick_score(runs, {"named"}), "50.00% (1/2)")

    def test_missing_or_invalid_named_run_is_incomplete(self) -> None:
        valid = summary_run("valid", {"car": {"exact": 2, "total": 3}})
        cases = (
            ("missing", [valid], {"valid", "missing"}),
            (
                "worker failure",
                [valid, summary_run("bad", {"car": {"exact": 2, "total": 3}}, error="failed")],
                {"valid", "bad"},
            ),
            (
                "trace failure",
                [
                    valid,
                    summary_run(
                        "bad",
                        {"car": {"exact": 2, "total": 3}},
                        comparison_error="bad trace",
                    ),
                ],
                {"valid", "bad"},
            ),
            (
                "no comparison",
                [valid, summary_run("bad", comparison_missing=True)],
                {"valid", "bad"},
            ),
            ("no runs", [], {"missing"}),
        )
        for label, runs, names in cases:
            with self.subTest(label=label):
                self.assertEqual(compare.car_tick_score(runs, names), "incomplete")

    def test_n_a_without_relevant_car_steps(self) -> None:
        cases = (
            ("empty names", [summary_run("a", {"car": {"exact": 1, "total": 1}})], set()),
            ("empty runs", [], set()),
            ("zero car total", [summary_run("a", {"car": {"exact": 0, "total": 0}})], {"a"}),
            ("ball only", [summary_run("a", {"ball": {"exact": 0, "total": 4}})], {"a"}),
            (
                "unrelated car steps",
                [
                    summary_run("a", {"car": {"exact": 0, "total": 0}}),
                    summary_run("b", {"car": {"exact": 9, "total": 9}}),
                ],
                {"a"},
            ),
        )
        for label, runs, names in cases:
            with self.subTest(label=label):
                self.assertEqual(compare.car_tick_score(runs, names), "n/a")

    def test_rows_group_all_mesh_and_fresh_probes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            written = (
                scenario_fixture(root, ("plain",), ticks=5)
                + scenario_fixture(root, ("mesh",), ticks=5, exercises_mesh_contact=True)
                + scenario_fixture(root, ("probe",), ticks=1, exercises_mesh_contact=True)
            )
            scenarios = [scenario for scenario, _ in written]
        runs = [
            summary_run("plain", {"car": {"exact": 8, "total": 10}}),
            summary_run("mesh", {"car": {"exact": 3, "total": 4}}),
            summary_run("probe", {"car": {"exact": 1, "total": 2}}),
        ]
        self.assertEqual(
            compare.car_tick_score_rows(scenarios, runs),
            [
                ("All scenarios", "75.00% (12/16)"),
                ("Mesh scenarios", "66.67% (4/6)"),
                ("Fresh one-tick mesh probes", "50.00% (1/2)"),
            ],
        )


class TraceCommandTests(unittest.TestCase):
    def test_trace_command_uses_the_strict_comparator(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference = root / "reference.trace"
            candidate = root / "candidate.trace"
            write_trace(reference, "0x3f800000")
            write_trace(candidate, "0x3f800000")
            args = SimpleNamespace(reference=reference, candidate=candidate)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(compare.command_traces(args, root), 0)

            write_trace(candidate, "0x3f800001")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(compare.command_traces(args, root), 1)


class ExitCodeTests(unittest.TestCase):
    def test_allow_mismatch_does_not_accept_incomplete_runs(self) -> None:
        different = SimpleNamespace(error=None, comparison=SimpleNamespace(ok=False, error=None))
        invalid = SimpleNamespace(error=None, comparison=SimpleNamespace(ok=False, error="missing tick"))
        self.assertEqual(compare.overall_exit_code([different], False), 1)
        self.assertEqual(compare.overall_exit_code([different], True), 0)
        self.assertEqual(compare.overall_exit_code([invalid], True), 1)


class RunCandidatesTests(unittest.TestCase):
    def test_one_reference_run_is_shared_by_every_candidate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = scenario_fixture(root, ("first", "second"))
            reference_bin = root / "reference"
            candidate_bins = {"sat": root / "sat", "gjk": root / "gjk"}
            worker, calls = fake_worker()
            with (
                mock.patch.object(compare.subprocess, "run", side_effect=worker),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                runs = compare.run_candidates(
                    scenarios, reference_bin, candidate_bins, None,
                    root / "out", 5.0, 0,
                )

            # Each scenario runs the reference once, before both candidates.
            self.assertEqual(
                calls,
                [
                    reference_bin,
                    candidate_bins["sat"],
                    candidate_bins["gjk"],
                    reference_bin,
                    candidate_bins["sat"],
                    candidate_bins["gjk"],
                ],
            )
            for index, (scenario, _) in enumerate(scenarios):
                shared = root / "out" / "reference" / f"{scenario.name}.trace"
                sat = runs["sat"][index]
                gjk = runs["gjk"][index]
                self.assertEqual(sat.reference_trace, shared)
                self.assertEqual(gjk.reference_trace, shared)
                self.assertEqual(sat.reference_trace, gjk.reference_trace)
                for run in (sat, gjk):
                    self.assertIsNone(run.error)
                    assert run.comparison is not None
                    self.assertTrue(run.comparison.ok)

    def test_reference_coverage_checks_apply_to_every_candidate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            check = compare.TraceCheck(
                0, "ball", -1, "pos.x",
                lambda value: value < 0, "wall rebound",
            )
            scenarios = scenario_fixture(root, ("coverage",), checks=(check,))
            candidate_bins = {"sat": root / "sat", "gjk": root / "gjk"}
            worker, _ = fake_worker()
            with (
                mock.patch.object(compare.subprocess, "run", side_effect=worker),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                runs = compare.run_candidates(
                    scenarios, root / "reference", candidate_bins, None,
                    root / "out", 5.0, 0,
                )

            # A consumed check would leave the second candidate unchecked.
            for label in candidate_bins:
                run = runs[label][0]
                self.assertIsNone(run.error)
                assert run.comparison is not None
                self.assertIsNotNone(run.comparison.error)
                self.assertIn("wall rebound", run.comparison.error)
                self.assertEqual(compare.overall_exit_code([run], True), 1)

    def test_reference_failure_rejects_stale_trace_and_skips_candidates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = scenario_fixture(root, ("broken_reference",))
            reference_bin = root / "reference"
            candidate_bins = {"sat": root / "sat", "gjk": root / "gjk"}
            stale = root / "out" / "reference" / "broken_reference.trace"
            stale.parent.mkdir(parents=True)
            write_trace(stale, "0x3f800000")
            worker, calls = fake_worker(fail={reference_bin})
            with (
                mock.patch.object(compare.subprocess, "run", side_effect=worker),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                runs = compare.run_candidates(
                    scenarios, reference_bin, candidate_bins, None,
                    root / "out", 5.0, 0,
                )

            # A failed reference is not rerun per candidate.
            self.assertEqual(calls, [reference_bin])
            # The stale trace is removed, so it cannot be accepted.
            self.assertFalse(stale.exists())
            for label in candidate_bins:
                run = runs[label][0]
                self.assertIsNone(run.comparison)
                self.assertIsNotNone(run.error)
                self.assertIn("failed with exit 1", run.error)
                self.assertEqual(run.reference_trace, stale)
                self.assertEqual(compare.overall_exit_code([run], True), 1)

    def test_candidate_failure_rejects_stale_trace_and_keeps_other_results(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = scenario_fixture(root, ("broken_candidate",))
            reference_bin = root / "reference"
            candidate_bins = {"sat": root / "sat", "gjk": root / "gjk"}
            stale = root / "out" / "sat" / "broken_candidate.trace"
            stale.parent.mkdir(parents=True)
            write_trace(stale, "0x3f800000")
            worker, calls = fake_worker(fail={candidate_bins["sat"]})
            with (
                mock.patch.object(compare.subprocess, "run", side_effect=worker),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                runs = compare.run_candidates(
                    scenarios, reference_bin, candidate_bins, None,
                    root / "out", 5.0, 0,
                )

            self.assertEqual(
                calls,
                [reference_bin, candidate_bins["sat"], candidate_bins["gjk"]],
            )
            failed = runs["sat"][0]
            # The stale candidate trace is removed, so it cannot be accepted.
            self.assertFalse(stale.exists())
            self.assertIsNone(failed.comparison)
            self.assertIsNotNone(failed.error)
            self.assertIn("failed with exit 1", failed.error)
            self.assertEqual(compare.overall_exit_code([failed], True), 1)

            passed = runs["gjk"][0]
            self.assertIsNone(passed.error)
            assert passed.comparison is not None
            self.assertTrue(passed.comparison.ok)
            self.assertTrue(failed.reference_trace.is_file())
            self.assertEqual(failed.reference_trace, passed.reference_trace)


class OutputLocationTests(unittest.TestCase):
    def test_generated_results_must_stay_out_of_tools(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            tracked = root / "tools" / "rocketgpu-parity" / "baseline"
            tracked.mkdir(parents=True)
            with self.assertRaises(SystemExit):
                compare.check_output_location(tracked, root)
            compare.check_output_location(root / "target" / "run", root)


class ReferencePinTests(unittest.TestCase):
    def test_baseline_revision_must_match_the_pin(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            baseline = Path(tmp)
            (baseline / "manifest.json").write_text(
                json.dumps({"rocketgpu_pin": {
                                    "expected_revision": compare.PINNED_REFERENCE_REVISION,
                                    "actual_revision": "deadbeef",
                                }}),
                encoding="utf-8",
            )
            self.assertEqual(
                compare.baseline_reference_revision(baseline), "deadbeef"
            )
            with self.assertRaises(SystemExit):
                compare.check_baseline_revision(baseline, False)

    def test_pinned_but_modified_checkout_is_not_verified(self) -> None:
        pin = {
            "verified": False,
            "actual_revision": compare.PINNED_REFERENCE_REVISION,
            "tracked_clean": False,
            "allow_unpinned": False,
        }
        with self.assertRaises(SystemExit):
            compare.verify_reference_pin(pin)

    def test_missing_baseline_manifest_is_not_an_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(
                compare.baseline_reference_revision(Path(tmp))
            )
            with contextlib.redirect_stdout(io.StringIO()):
                compare.check_baseline_revision(Path(tmp), False)


class RustFeatureTests(unittest.TestCase):
    def test_worker_feature_is_always_selected_once(self) -> None:
        self.assertEqual(
            compare.cargo_features(), [compare.RUST_WORKER_FEATURE]
        )
        self.assertEqual(
            compare.cargo_features(["parallel", compare.RUST_WORKER_FEATURE]),
            [compare.RUST_WORKER_FEATURE, "parallel"],
        )

    def test_reference_pin_metadata_names_the_pinned_revision(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pin = compare.reference_pin_metadata(Path(tmp), False)
        self.assertEqual(
            pin["expected_revision"], compare.PINNED_REFERENCE_REVISION
        )
        self.assertEqual(pin["expected_version"], compare.PINNED_REFERENCE_VERSION)
        self.assertIsNone(pin["actual_revision"])
        self.assertFalse(pin["verified"])
        self.assertFalse(pin["allow_unpinned"])

    def test_unpinned_reference_is_refused_by_default(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(SystemExit):
                compare.verify_reference_pin(compare.reference_pin_metadata(Path(tmp), False))

    def test_feature_forwarding_and_manifest_provenance(self) -> None:
        cases = [
            (None, [], False, "declared-not-verified"),
            ("", [], False, "declared-not-verified"),
            (" parallel ", ["parallel"], True, "built-with-selected-features"),
            (
                "rlbot,parallel",
                ["rlbot", "parallel"],
                True,
                "built-with-selected-features",
            ),
            (
                "rlbot, rlbot,,parallel",
                ["rlbot", "parallel"],
                True,
                "built-with-selected-features",
            ),
        ]
        for raw, expected, verified, provenance in cases:
            with self.subTest(raw=raw, verified=verified):
                parsed = compare.parse_rust_features(raw)
                self.assertEqual(parsed, expected)

                command = compare.rust_build_command(Path("/target"), parsed)
                self.assertEqual(command.count("--features"), 1)
                self.assertEqual(
                    command[command.index("--features") + 1],
                    ",".join(compare.cargo_features(expected)),
                )

                with tempfile.TemporaryDirectory() as tmp:
                    root = Path(tmp)
                    manifest_path = root / "manifest.json"
                    compare.write_manifest(
                        manifest_path,
                        "test",
                        root,
                        root / "reference-source",
                        root / "reference-bin",
                        root / "candidate-bin",
                        None,
                        root,
                        "test-revision",
                        [],
                        False,
                        parsed,
                        verified,
                    )
                    manifest = json.loads(
                        manifest_path.read_text(encoding="utf-8")
                    )
                    self.assertEqual(
                        manifest["candidate_features"],
                        {
                            "selected": expected,
                            "worker_feature": compare.RUST_WORKER_FEATURE,
                            "verified_built": verified,
                            "provenance": provenance,
                        },
                    )
                    self.assertEqual(
                        manifest["candidate_worker"]["required_feature"],
                        compare.RUST_WORKER_FEATURE,
                    )
                    self.assertEqual(
                        manifest["rocketgpu_pin"]["expected_revision"],
                        compare.PINNED_REFERENCE_REVISION,
                    )


def local_frames_fixture(path: Path, names: tuple[str, str, str, str] | None = None) -> None:
    names = names or ("mesh_3.cmf", "mesh_4.cmf", "mesh_5.cmf", "mesh_6.cmf")
    lines = ["RSLOCAL 1"]
    for name in names:
        lines.append(f"component {name} 1 1 0 0 0")
        lines.append("0 1065353216 0")
    lines.append("end")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


class LocalFramesContractTests(unittest.TestCase):
    def test_contract_parser_accepts_four_components(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            local_frames_fixture(path)
            components = compare.parse_local_frames_file(path)
        self.assertEqual(len(components), 4)
        self.assertEqual(components[0]["filename"], "mesh_3.cmf")
        self.assertEqual(components[0]["triangle_count"], 1)
        self.assertEqual(components[0]["vertex_count"], 1)

    def test_contract_parser_rejects_duplicate_names(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            local_frames_fixture(
                path, ("mesh_3.cmf", "mesh_3.cmf", "mesh_5.cmf", "mesh_6.cmf")
            )
            with self.assertRaisesRegex(ValueError, "duplicate"):
                compare.parse_local_frames_file(path)

    def test_contract_parser_rejects_missing_end(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            path.write_text(
                "RSLOCAL 1\ncomponent mesh_3.cmf 1 1 0 0 0\n0 1065353216 0\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "missing `end`"):
                compare.parse_local_frames_file(path)

    def test_contract_parser_rejects_short_vertex_stream(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            path.write_text(
                "RSLOCAL 1\ncomponent mesh_3.cmf 1 2 0 0 0\n0 1065353216 0\nend\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "needs 6 vertex values"):
                compare.parse_local_frames_file(path)

    def test_contract_parser_rejects_non_u32_and_extra_data(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            local_frames_fixture(path)
            text = path.read_text(encoding="utf-8")
            path.write_text(text.replace("1065353216", "-1", 1), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "unsigned decimal u32"):
                compare.parse_local_frames_file(path)

            local_frames_fixture(path)
            path.write_text(path.read_text(encoding="utf-8") + "extra\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "data after `end`"):
                compare.parse_local_frames_file(path)

    def test_contract_parser_rejects_path_component_name(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.rgsl"
            local_frames_fixture(
                path, ("dir/mesh_3.cmf", "mesh_4.cmf", "mesh_5.cmf", "mesh_6.cmf")
            )
            with self.assertRaisesRegex(ValueError, "simple basename"):
                compare.parse_local_frames_file(path)

    def test_export_options_require_build_reference_and_soccar(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with self.assertRaisesRegex(SystemExit, "build-reference"):
                compare.validate_local_frames_options(True, False, root)
            with self.assertRaisesRegex(SystemExit, "soccar"):
                compare.validate_local_frames_options(True, True, root)
            (root / "soccar").mkdir()
            compare.validate_local_frames_options(True, True, root)
            compare.validate_local_frames_options(False, False, None)

    def test_export_requires_verified_pin(self) -> None:
        with self.assertRaisesRegex(SystemExit, "verified pinned"):
            compare.require_verified_pin_for_local_frames(True, {"verified": False})
        compare.require_verified_pin_for_local_frames(True, {"verified": True})
        compare.require_verified_pin_for_local_frames(False, {"verified": False})

    def test_exporter_output_is_validated_and_stale_file_is_replaced(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            exporter = root / "rg_local_frames"
            exporter.write_text("fake", encoding="utf-8")
            mesh_dir = root / "meshes"
            (mesh_dir / "soccar").mkdir(parents=True)
            out = root / "frames.rgsl"
            out.write_text("stale", encoding="utf-8")

            def run(command, **kwargs):
                local_frames_fixture(Path(command[command.index("--out") + 1]))
                return SimpleNamespace(returncode=0, stdout="", stderr="")

            with (
                mock.patch.object(compare.subprocess, "run", side_effect=run),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                components = compare.export_local_frames(exporter, mesh_dir, out, 5.0)
            self.assertEqual(len(components), 4)
            self.assertTrue(out.read_text(encoding="utf-8").startswith("RSLOCAL 1"))

    def test_metadata_records_digests(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            mesh_dir = root / "meshes"
            (mesh_dir / "soccar").mkdir(parents=True)
            for name in ("mesh_3.cmf", "mesh_4.cmf", "mesh_5.cmf", "mesh_6.cmf"):
                (mesh_dir / "soccar" / name).write_bytes(name.encode())
            frames = root / "frames.rgsl"
            local_frames_fixture(frames)
            exporter = root / "rg_local_frames"
            exporter.write_text("fake", encoding="utf-8")
            components = compare.parse_local_frames_file(frames)
            metadata = compare.local_frames_metadata(
                frames, exporter, {"actual_revision": "rev", "verified": True},
                mesh_dir, components,
            )
            self.assertEqual(metadata["sha256"], compare.sha256_file(frames))
            self.assertEqual(metadata["exporter_sha256"], compare.sha256_file(exporter))
            self.assertEqual(
                metadata["source_cmf_sha256"]["mesh_3.cmf"],
                compare.sha256_file(mesh_dir / "soccar" / "mesh_3.cmf"),
            )

    def test_candidate_only_local_frames_argument(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = scenario_fixture(root, ("one",))
            commands: list[list[str]] = []

            def run(command, **kwargs):
                commands.append(list(command))
                write_trace(Path(command[command.index("--trace") + 1]), "0x3f800000")
                return SimpleNamespace(returncode=0, stdout="", stderr="")

            with (
                mock.patch.object(compare.subprocess, "run", side_effect=run),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                compare.run_candidates(
                    scenarios, root / "reference", {"gjk": root / "gjk"}, None,
                    root / "out", 5.0, 0,
                    candidate_args=("--local-frames", str(root / "frames.rgsl")),
                )
            self.assertNotIn("--local-frames", commands[0])
            self.assertIn("--local-frames", commands[1])
            self.assertEqual(
                commands[1][commands[1].index("--local-frames") + 1],
                str(root / "frames.rgsl"),
            )

    def test_manifest_and_report_record_local_frames(self) -> None:
        metadata = {
            "path": "frames.rgsl",
            "sha256": "abc",
            "exporter": "rg_local_frames",
            "exporter_sha256": "def",
            "reference_revision": "rev",
            "components": [{}, {}, {}, {}],
        }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest_path = root / "manifest.json"
            compare.write_manifest(
                manifest_path, "test", root, root / "reference-source",
                root / "reference-bin", root / "candidate-bin", None, root,
                "test-revision", [], False, local_frames=metadata,
            )
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            self.assertEqual(manifest["local_frames"], metadata)

            report_path = root / "REPORT.md"
            compare.write_report(
                report_path, "test", root / "reference-bin",
                root / "candidate-bin", [], [], local_frames=metadata,
            )
            report = report_path.read_text(encoding="utf-8")
            self.assertIn("## Local frames", report)
            self.assertIn("frames.rgsl", report)
            self.assertIn("abc", report)

    def test_report_omits_local_frames_when_not_opted_in(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "REPORT.md"
            compare.write_report(
                path, "test", Path("reference"), Path("candidate"), [], [],
            )
            self.assertNotIn("## Local frames", path.read_text(encoding="utf-8"))

    def test_export_flag_is_opt_in(self) -> None:
        parser = argparse.ArgumentParser()
        compare.add_common_arguments(parser, local_frames=True)
        self.assertTrue(parser.parse_args(["--export-local-frames"]).export_local_frames)
        self.assertFalse(parser.parse_args([]).export_local_frames)
        self.assertTrue(parser.parse_args(["--match-reference-goal-order"]).match_reference_goal_order)
        self.assertFalse(parser.parse_args([]).match_reference_goal_order)
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            parser.parse_args(["--match-reference-goal-order", "--export-local-frames"])

        disabled = argparse.ArgumentParser()
        compare.add_common_arguments(disabled)
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            disabled.parse_args(["--export-local-frames"])


if __name__ == "__main__":
    unittest.main()
