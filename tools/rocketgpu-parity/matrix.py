#!/usr/bin/env python3
"""Compare both RocketSim collision builds with one pinned reference run."""

import argparse
import math
import os
import shlex
import sys
import time
from pathlib import Path

from compare import (
    Comparison,
    Scenario,
    ScenarioRun,
    aggregate_runs,
    build_reference,
    build_rust_example,
    check_output_location,
    compare_traces,
    git_revision,
    overall_exit_code,
    print_aggregate,
    print_comparison,
    reference_pin_metadata,
    run_candidates,
    selected_scenarios,
    verify_reference_pin,
    write_manifest,
    write_report,
    write_scenario_files,
)

FEATURES = {"sat": [], "gjk": ["box-triangle-gjk"]}


def valid(run: ScenarioRun) -> bool:
    return run.error is None and run.comparison is not None and run.comparison.error is None


def first_difference(result: Comparison | None) -> str:
    if result is None:
        return "not compared"
    if result.error is not None:
        return "error"
    if result.first is None:
        return "exact"

    first = result.first
    entity = f"car {first.index}" if first.entity == "car" else first.entity
    return f"tick {first.tick}, {entity}, `{first.field_name}`"


def bit_score(exact: int, total: int) -> str:
    if not total:
        return "n/a"
    return f"{100 * exact / total:.2f}% ({exact:,}/{total:,})"


def car_tick_score(runs: list[ScenarioRun], names: set[str]) -> str:
    by_name = {run.name: run for run in runs}
    exact = total = 0
    for name in names:
        run = by_name.get(name)
        if run is None or not valid(run):
            return "incomplete"

        result = run.comparison
        assert result is not None
        stats = result.stepped_physical_by_entity.get("car")
        if stats is not None:
            exact += stats["exact"]
            total += stats["total"]

    return bit_score(exact, total)


def bit_score_rows(
    scenarios: list[Scenario], runs: dict[str, list[ScenarioRun]]
) -> list[tuple[str, str, str]]:
    mesh_scenarios = [scenario for scenario in scenarios if scenario.exercises_mesh_contact]
    scopes = (
        ("Mesh scenarios", {scenario.name for scenario in mesh_scenarios}),
        ("Fresh one-tick mesh probes", {scenario.name for scenario in mesh_scenarios if scenario.ticks == 1}),
        ("All scenarios", {scenario.name for scenario in scenarios}),
    )
    return [
        (scope, car_tick_score(runs["sat"], names), car_tick_score(runs["gjk"], names))
        for scope, names in scopes
    ]


def write_matrix_report(
    out: Path, runs: dict[str, list[ScenarioRun]], scores: list[tuple[str, str, str]]
) -> bool:
    """Report bit scores and first differences. Return false on a trace error."""
    lines = [
        "# RocketSim parity matrix",
        "",
        "Both builds use the same scenario inputs and RocketGPU reference traces.",
        "",
        "## Bit-perfect car physics",
        "",
        "A car tick counts as bit-perfect only when all 18 position, rotation,",
        "linear velocity, and angular velocity values match. The score excludes",
        "the ball and the tick 0 import. Each stepped car tick has equal weight.",
        "",
        "| Scope | Default SAT | GJK |",
        "| --- | ---: | ---: |",
        *(f"| {scope} | {sat} | {gjk} |" for scope, sat, gjk in scores),
        "",
        "The mesh score includes all steps in those cases, not just contact",
        "ticks. Earlier differences, including differences on import, can affect",
        "later steps. The fresh probes each step a new arena once near impact.",
        "",
        "## Exact output across all fields",
        "",
        "Each record is one body at one tick. The pose and motion column includes tick 0.",
        "",
        "| Build | Exact scenarios | Mismatches | Errors | Exact imports | Exact steps | Exact pose and motion |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for label, mode_runs in runs.items():
        stats = aggregate_runs(mode_runs)
        steps = (
            "incomplete" if stats["scenarios_errors"]
            else bit_score(stats["stepping_exact"], stats["stepping_records"])
        )
        lines.append(
            f"| [{label.upper()}]({label}/REPORT.md) "
            f"| {stats['scenarios_exact']}/{len(mode_runs)} "
            f"| {stats['scenarios_mismatched']} | {stats['scenarios_errors']} "
            f"| {stats['tick0_exact']}/{stats['tick0_records']} "
            f"| {steps} "
            f"| {stats['physical_exact']}/{stats['physical_records']} |"
        )

    lines.extend([
        "",
        "## First differing field by scenario",
        "",
        "| Scenario | RocketGPU vs SAT | RocketGPU vs GJK | SAT vs GJK |",
        "| --- | --- | --- | --- |",
    ])
    ok = True
    for sat, gjk in zip(runs["sat"], runs["gjk"], strict=True):
        direct = None
        if valid(sat) and valid(gjk):
            direct = compare_traces(sat.candidate_trace, gjk.candidate_trace)
            if direct.error is not None:
                print_comparison(f"sat-vs-gjk/{sat.name}", direct, None)
                ok = False
        sat_first = first_difference(sat.comparison) if valid(sat) else "error"
        gjk_first = first_difference(gjk.comparison) if valid(gjk) else "error"
        lines.append(f"| `{sat.name}` | {sat_first} | {gjk_first} | {first_difference(direct)} |")

    (out / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return ok


def main() -> int:
    root = Path(__file__).resolve().parents[2]
    generated = root / "target" / "rocketgpu-parity"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--reference-source",
        type=Path,
        default=Path(os.environ.get("ROCKETGPU_SOURCE_DIR", str(root.parent / "RocketGPU"))),
    )
    parser.add_argument("--mesh-dir", type=Path, required=True)
    parser.add_argument("--build-dir", type=Path, default=generated / "matrix-build")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--scenario", action="append", metavar="NAME")
    parser.add_argument("--timeout", type=float, default=120.0, help="seconds per worker run")
    parser.add_argument(
        "--allow-mismatch", action="store_true", help="report bit differences without failing"
    )
    args = parser.parse_args()

    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    mesh_dir = args.mesh_dir.resolve()
    if not (mesh_dir / "soccar").is_dir():
        parser.error(f"Soccar collision mesh directory not found in {mesh_dir}")

    scenarios = selected_scenarios(args.scenario, mesh_dir, False, extended=True)
    if not scenarios:
        parser.error("no scenarios selected")

    out = (args.out or generated / "matrix" / time.strftime("%Y%m%d-%H%M%S")).resolve()
    build_dir = args.build_dir.resolve()
    check_output_location(out, root)
    check_output_location(build_dir, root)
    if out.is_relative_to(build_dir) or build_dir.is_relative_to(out):
        parser.error("--out and --build-dir must use separate directories")
    if out.exists():
        parser.error(f"output directory already exists: {out}")

    reference_source = args.reference_source.resolve()
    pin = reference_pin_metadata(reference_source, False)
    verify_reference_pin(pin)
    pin["binary_provenance"] = "built-from-checkout"

    reference_bin = build_reference(root, reference_source, build_dir / "reference")
    candidate_bins = {
        label: build_rust_example(root, build_dir / label, features)
        for label, features in FEATURES.items()
    }

    out.mkdir(parents=True, exist_ok=False)
    max_ticks = max(scenario.ticks for scenario in scenarios)
    inputs = write_scenario_files(scenarios, out / "scenarios", max_ticks)
    runs = run_candidates(inputs, reference_bin, candidate_bins, mesh_dir, out, args.timeout, max_ticks)

    command = shlex.join(sys.argv)
    revision = git_revision(root)
    for label, mode_runs in runs.items():
        for run in mode_runs:
            if not valid(run):
                print_comparison(f"{label}/{run.name}", run.comparison, run.error)
        print(f"\n{label.upper()} vs RocketGPU")
        print_aggregate(mode_runs)
        write_manifest(
            out / label / "manifest.json", command, root, reference_source,
            reference_bin, candidate_bins[label], mesh_dir, root, revision,
            mode_runs, args.allow_mismatch, FEATURES[label], True, pin, "argument",
        )
        write_report(out / label / "REPORT.md", command, reference_bin, candidate_bins[label], mode_runs)

    scores = bit_score_rows(scenarios, runs)
    print("\nBit-perfect car physics vs RocketGPU (steps only)")
    for scope, sat, gjk in scores:
        print(f"{scope}: SAT {sat}, GJK {gjk}")

    report_ok = write_matrix_report(out, runs, scores)
    print(f"\nMatrix report: {out / 'REPORT.md'}")
    failed = any(overall_exit_code(mode_runs, args.allow_mismatch) for mode_runs in runs.values())
    return int(not report_ok or failed)


if __name__ == "__main__":
    sys.exit(main())
