#!/usr/bin/env python3
"""Self-tests for the exact-bit trace comparator."""

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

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
            write_trace(reference, "0x00000000")
            write_trace(candidate, "0x80000000")
            result = compare.compare_traces(reference, candidate)
            self.assertFalse(result.ok)
            self.assertIsNotNone(result.first)
            assert result.first is not None
            self.assertEqual(result.first.field_name, "pos.x")
            self.assertEqual(result.first.reference, 0x00000000)
            self.assertEqual(result.first.candidate, 0x80000000)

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
            compare.cargo_features(["box-triangle-gjk", compare.RUST_WORKER_FEATURE]),
            [compare.RUST_WORKER_FEATURE, "box-triangle-gjk"],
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
            (" box-triangle-gjk ", ["box-triangle-gjk"], True, "built-with-selected-features"),
            (
                "box-triangle-gjk,parallel",
                ["box-triangle-gjk", "parallel"],
                True,
                "built-with-selected-features",
            ),
            (
                "box-triangle-gjk, box-triangle-gjk,,parallel",
                ["box-triangle-gjk", "parallel"],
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


if __name__ == "__main__":
    unittest.main()
