//! Compare RocketSim v3 and RocketGPU with RLPR v12 captures.

#[allow(dead_code)]
#[path = "rlpr_metric/common/mod.rs"]
mod common;
#[path = "rlpr_metric/metadata.rs"]
mod metadata;
#[path = "rlpr_metric/rocketgpu.rs"]
mod rocketgpu;
#[path = "rlpr_metric/score.rs"]
mod score;
#[path = "rlpr_metric/timeline.rs"]
mod timeline;
#[allow(dead_code)]
#[path = "rlpr_metric/v3/mod.rs"]
mod v3;

use std::{
    collections::BTreeSet,
    fmt::Write as _,
    fs,
    num::NonZeroUsize,
    path::{Path, PathBuf},
    process::ExitCode,
    slice::from_ref,
    sync::OnceLock,
    thread,
};

use clap::{Parser, ValueEnum};
use rocketsim::{PhysState, Team};
use rocketsim_test::rlpr::{
    Recording,
    cpp_records::{CarRecord, ControlsRecord, PhysRecord},
    tick_record::TickRecord,
};
use score::{Count, Score};
use timeline::{Plan, Window};
use v3::{PadCredit, ReplayHistory, ReplaySeed};

#[derive(Clone, Copy, ValueEnum)]
enum Backend {
    V3,
    #[value(name = "rocketgpu")]
    RocketGpu,
    Both,
}

#[derive(Clone, Copy)]
enum Engine {
    V3,
    RocketGpu,
}

impl Engine {
    fn name(self) -> &'static str {
        match self {
            Self::V3 => "RocketSim v3",
            Self::RocketGpu => "RocketGPU",
        }
    }
}

impl Backend {
    fn engines(self) -> &'static [Engine] {
        match self {
            Self::V3 => &[Engine::V3],
            Self::RocketGpu => &[Engine::RocketGpu],
            Self::Both => &[Engine::V3, Engine::RocketGpu],
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum Pads {
    Recorded,
    Simulated,
}

impl Pads {
    fn name(self) -> &'static str {
        match self {
            Self::Recorded => "recorded",
            Self::Simulated => "simulated",
        }
    }
}

#[derive(Parser)]
#[command(about = "Compare exact physics frames with RLPR v12 captures")]
struct Args {
    /// RLPR v12 inputs, in report order. Defaults to all bundled recordings.
    rlpr_files: Vec<PathBuf>,

    /// Simulator to compare with the capture.
    #[arg(long, value_enum, default_value = "v3")]
    backend: Backend,

    /// Path to the rg_rlpr_worker executable. Required for RocketGPU.
    #[arg(long)]
    rocketgpu_worker: Option<PathBuf>,

    /// Collision mesh directory that contains soccar/.
    #[arg(long, default_value = "collision_meshes")]
    mesh_dir: PathBuf,

    /// Replay recorded pad pickups. Simulate pads when a window lacks pickup data.
    #[arg(long, value_enum, default_value = "recorded")]
    pads: Pads,

    /// Maximum number of steps per seed. Use 1 for a one-step probe.
    #[arg(long, default_value = "120")]
    segment_ticks: NonZeroUsize,

    /// Use one seed per uninterrupted run. Inactive rounds and capture gaps still end a run.
    #[arg(long, conflicts_with = "segment_ticks")]
    continuous: bool,

    /// Drop all rows before the first observed kickoff in each recording.
    #[arg(long)]
    from_first_kickoff: bool,

    /// Probe one step from the preceding logical row into this source row.
    ///
    /// Requires exactly one explicitly supplied recording.
    #[arg(long, value_name = "ROW")]
    step_row: Option<usize>,

    /// Maximum recordings in flight. Each backend uses its own thread.
    #[arg(long)]
    jobs: Option<NonZeroUsize>,

    /// Body preset per recording slot. Overrides the roster metadata.
    #[arg(long, value_delimiter = ',', value_parser = parse_body)]
    car_bodies: Vec<usize>,

    /// Team per recording slot. Overrides the roster metadata.
    #[arg(long, value_delimiter = ',', value_parser = metadata::parse_team)]
    car_teams: Vec<Team>,

    /// Dodge deadzone for every car, in the range 0 to 1.
    #[arg(long, default_value_t = 0.5)]
    dodge_deadzone: f32,
}

impl Args {
    fn window_ticks(&self) -> NonZeroUsize {
        if self.continuous {
            NonZeroUsize::MAX
        } else {
            self.segment_ticks
        }
    }
}

fn discover_recordings(directory: &Path) -> Result<Vec<PathBuf>, String> {
    let read_error = |error| format!("cannot read recordings in {}: {error}", directory.display());
    let mut paths = Vec::new();
    for entry in fs::read_dir(directory).map_err(read_error)? {
        let entry = entry.map_err(read_error)?;
        let name = entry.file_name();
        if name
            .to_str()
            .is_some_and(|name| name.ends_with(".rlpr") || name.ends_with(".rlpr.zst"))
        {
            let path = entry.path();
            if path.is_file() {
                paths.push(path);
            }
        }
    }
    if paths.is_empty() {
        return Err(format!(
            "no .rlpr or .rlpr.zst files in {}",
            directory.display()
        ));
    }
    paths.sort_unstable();
    Ok(paths)
}

fn parse_body(body: &str) -> Result<usize, String> {
    common::BODY_PRESET_NAMES
        .iter()
        .position(|name| name.eq_ignore_ascii_case(body.trim()))
        .ok_or_else(|| {
            format!(
                "unknown body {body:?}; expected {}",
                common::BODY_PRESET_NAMES.join(", ")
            )
        })
}

struct Roster {
    bodies: Vec<usize>,
    teams: Vec<Team>,
}

impl Roster {
    fn load(path: &Path, car_slots: usize, args: &Args) -> Result<Self, String> {
        if !(1..=common::MAX_SCORED_CARS).contains(&car_slots) {
            return Err(format!("invalid roster size: {car_slots}"));
        }
        let mut roster = if args.car_bodies.is_empty() || args.car_teams.is_empty() {
            let meta = metadata::load(path, car_slots)?.ok_or_else(|| {
                "no roster metadata: supply --car-bodies and --car-teams in recording slot order"
                    .to_string()
            })?;
            Self {
                bodies: meta.car_bodies,
                teams: meta.car_teams,
            }
        } else {
            Self {
                bodies: Vec::new(),
                teams: Vec::new(),
            }
        };
        if !args.car_bodies.is_empty() {
            roster.bodies.clone_from(&args.car_bodies);
        }
        if !args.car_teams.is_empty() {
            roster.teams.clone_from(&args.car_teams);
        }
        if roster.bodies.len() != car_slots || roster.teams.len() != car_slots {
            return Err(format!(
                "expected {car_slots} bodies and teams, got {} bodies and {} teams",
                roster.bodies.len(),
                roster.teams.len()
            ));
        }
        Ok(roster)
    }

    fn v3_backend(&self, dodge_deadzone: f32) -> v3::V3Backend {
        let mut backend = v3::V3Backend::with_dodge_deadzone(dodge_deadzone);
        backend.set_bodies(&self.bodies);
        backend.set_teams(&self.teams);
        backend
    }
}

#[derive(Default)]
struct Measurement {
    imports: Score,
    steps: Score,
    pad_inputs: PadInputs,
}

#[derive(Default)]
struct PadInputs {
    recorded_steps: usize,
    simulated_steps: usize,
    credits: usize,
}

impl std::fmt::Display for PadInputs {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} steps with recorded pads ({} pickups), {} with simulated pads",
            self.recorded_steps, self.credits, self.simulated_steps
        )
    }
}

type ProbeVisitor<'a> = &'a mut dyn FnMut(usize, &[PhysState]);

fn measure(
    plan: &Plan,
    history: &ReplayHistory,
    windows: &[Window],
    pads: Pads,
    mut probe: Option<ProbeVisitor<'_>>,
    mut replay: impl FnMut(
        &ReplaySeed<'_>,
        &[&TickRecord],
        Option<&[Vec<PadCredit>]>,
        &mut dyn FnMut(&[PhysState]) -> Result<(), String>,
    ) -> Result<(), String>,
) -> Result<Measurement, String> {
    let mut result = Measurement::default();
    let mut targets = Vec::new();
    for window in windows {
        let seed = history.seed(&plan.ticks, window.seed, window.run_start);
        targets.clear();
        targets.extend(&plan.ticks[window.seed + 1..=window.end]);
        let credits = match pads {
            Pads::Recorded => history.recorded_pad_credits(&plan.ticks[window.seed..=window.end]),
            Pads::Simulated => None,
        };
        if let Some(credits) = &credits {
            result.pad_inputs.recorded_steps += targets.len();
            result.pad_inputs.credits += credits.iter().map(Vec::len).sum::<usize>();
        } else {
            result.pad_inputs.simulated_steps += targets.len();
        }
        let mut index = window.seed;
        let mut visit = |state: &[PhysState]| {
            if index > window.end {
                return Err("backend returned an extra frame".to_string());
            }
            let score = if index == window.seed {
                &mut result.imports
            } else {
                &mut result.steps
            };
            score.record(plan.source_rows[index], &plan.ticks[index], state)?;
            if let Some(callback) = probe.as_mut() {
                callback(index, state);
            }
            index += 1;
            Ok(())
        };
        let seed_row = plan.source_rows[window.seed];
        replay(&seed, &targets, credits.as_deref(), &mut visit)
            .map_err(|error| format!("window seeded at row {seed_row}: {error}"))?;
        if index != window.end + 1 {
            return Err(format!(
                "window seeded at row {seed_row}: backend returned too few frames"
            ));
        }
    }
    Ok(result)
}

/// Match both the import and the result of a one-step confirmation.
fn exact_v3_step(
    plan: &Plan,
    history: &ReplayHistory,
    step: &Window,
    pads: Pads,
    backend: &mut v3::V3Backend,
) -> bool {
    measure(
        plan,
        history,
        from_ref(step),
        pads,
        None,
        |seed, targets, credits, visit| backend.replay_window(seed, targets, credits, visit),
    )
    .is_ok_and(|m| m.imports.frames.exact == 1 && m.steps.frames.exact == 1)
}

/// Confirm the earlier bumps that may still be active after one missing frame.
fn confirm_seed_bumps(
    args: &Args,
    roster: &Roster,
    plan: &Plan,
    windows: &[Window],
    history: &mut ReplayHistory,
) -> usize {
    let candidates: BTreeSet<_> = windows
        .chunk_by(|a, b| a.run_start == b.run_start)
        .flat_map(|run| history.bump_candidates_before_gap(&plan.ticks, run[0].run_start))
        .map(|event| event.tick)
        .collect();
    if candidates.is_empty() {
        return 0;
    }
    let mut backend = roster.v3_backend(args.dodge_deadzone);
    let mut confirmed = Vec::new();
    for row in candidates {
        if let Ok(step) = plan.select_step_window(plan.source_rows[row])
            && exact_v3_step(plan, history, &step, args.pads, &mut backend)
        {
            confirmed.extend(backend.last_step_bumps(row));
        }
    }
    let count = confirmed.len();
    history.set_confirmed_bumps(confirmed);
    count
}

/// Retain cooldowns from exact steps into a new contact within a seed's run.
/// A contact flag selects a probe. It does not prove a cooldown.
fn confirm_contact_bumps(
    args: &Args,
    roster: &Roster,
    plan: &Plan,
    windows: &[Window],
    history: &mut ReplayHistory,
) -> usize {
    let Some(last) = windows.last() else {
        return 0;
    };
    let mut backend = None;
    let mut confirmed = Vec::new();
    for (index, pair) in plan.ticks[..=last.seed].windows(2).enumerate() {
        if !pair[0]
            .car_records
            .iter()
            .zip(&pair[1].car_records)
            .any(|(prev, car)| car.is_available() && car.is_touching_car && !prev.is_touching_car)
        {
            continue;
        }
        let row = index + 1;
        let next_seed = windows.partition_point(|window| window.seed < row);
        if windows.get(next_seed).is_none_or(|window| {
            row <= window.run_start || window.seed - row >= common::BUMP_COOLDOWN_TICKS
        }) {
            continue;
        }
        if let Ok(step) = plan.select_step_window(plan.source_rows[row]) {
            let backend = backend.get_or_insert_with(|| roster.v3_backend(args.dodge_deadzone));
            if exact_v3_step(plan, history, &step, args.pads, backend) {
                confirmed.extend(backend.last_step_bump_registrations(row));
            }
        }
    }
    let count = confirmed.len();
    history.set_contact_bumps(confirmed);
    count
}

/// Confirm the extra hits in a step that matches the ball and the hitting cars.
fn confirm_extra_hit_step(
    plan: &Plan,
    history: &ReplayHistory,
    step: &Window,
    pads: Pads,
    backend: &mut v3::V3Backend,
) -> Option<u8> {
    let mut matched_cars = 0;
    let mut match_cars = |index: usize, states: &[PhysState]| {
        if index != step.end {
            return;
        }
        for (slot, (car, state)) in plan.ticks[index].car_records.iter().zip(states).enumerate() {
            if car.is_available() && score::motion_matches(&car.phys, state) {
                matched_cars |= 1 << slot;
            }
        }
    };
    let exact = measure(
        plan,
        history,
        from_ref(step),
        pads,
        Some(&mut match_cars),
        |seed, targets, credits, visit| backend.replay_window(seed, targets, credits, visit),
    )
    .is_ok_and(|m| {
        m.imports.frames.exact == 1 && m.steps.ball.exact == 1 && m.steps.non_finite_bodies == 0
    });
    let hits = backend.last_step_extra_hits();
    (exact && hits & !matched_cars == 0).then_some(hits)
}

/// Confirm extra hits by replaying the recorded step into a seed.
///
/// Use the same original history for every check. Apply the confirmed gates
/// afterward so the result does not depend on which other seeds are tested.
fn confirm_seed_hits(
    args: &Args,
    roster: &Roster,
    plan: &Plan,
    windows: &[Window],
    history: &mut ReplayHistory,
) -> usize {
    let mut backend = None;
    let mut confirmed = Vec::new();
    for window in windows {
        let row = &plan.ticks[window.seed];
        if window.seed == window.run_start
            || !history.needs_extra_hit_confirmation(window.seed, row)
        {
            continue;
        }
        let preceding_step = Window {
            seed: window.seed - 1,
            end: window.seed,
            run_start: window.run_start,
        };
        let backend = backend.get_or_insert_with(|| roster.v3_backend(args.dodge_deadzone));
        if let Some(hits) =
            confirm_extra_hit_step(plan, history, &preceding_step, args.pads, backend)
        {
            if hits != 0 {
                confirmed.push((window.seed, hits));
            }
            continue;
        }

        // The step into the seed can depend on another unknown gate. Find the
        // first unresolved touch in the run, then confirm each step in order.
        let mut first = window.seed;
        while first - 1 > window.run_start
            && history.needs_extra_hit_confirmation(first - 1, &plan.ticks[first - 1])
        {
            first -= 1;
        }
        if first == window.seed {
            continue;
        }

        // An exact step with no extra hit does not break the chain.
        let final_hits = (first..=window.seed).try_fold(0, |hits, target| {
            let step = Window {
                seed: target - 1,
                end: target,
                run_start: window.run_start,
            };
            history.with_extra_hits(step.seed, &plan.ticks[step.seed], hits, |history| {
                confirm_extra_hit_step(plan, history, &step, args.pads, backend)
            })
        });
        if let Some(hits) = final_hits
            && hits != 0
        {
            confirmed.push((window.seed, hits));
        }
    }

    confirmed
        .into_iter()
        .map(|(seed, hits)| history.confirm_extra_hits(seed, &plan.ticks[seed], hits))
        .sum()
}

fn run_engine(
    engine: Engine,
    args: &Args,
    roster: &Roster,
    plan: &Plan,
    history: &ReplayHistory,
    windows: &[Window],
    probe: Option<ProbeVisitor<'_>>,
) -> Result<Measurement, String> {
    if windows.is_empty() {
        return Ok(Measurement::default());
    }
    match engine {
        Engine::V3 => {
            let mut arena = roster.v3_backend(args.dodge_deadzone);
            measure(
                plan,
                history,
                windows,
                args.pads,
                probe,
                |seed, targets, credits, visit| arena.replay_window(seed, targets, credits, visit),
            )
        }
        Engine::RocketGpu => {
            let mut worker = rocketgpu::Worker::start(
                args.rocketgpu_worker
                    .as_deref()
                    .expect("validated worker path"),
                &args.mesh_dir,
                &roster.bodies,
                &roster.teams,
                args.dodge_deadzone,
            )?;
            let result = measure(
                plan,
                history,
                windows,
                args.pads,
                probe,
                |seed, targets, credits, visit| worker.replay_window(seed, targets, credits, visit),
            )?;
            worker.finish()?;
            Ok(result)
        }
    }
}

struct Report {
    sha256: String,
    roster: Roster,
    raw_rows: usize,
    windows: usize,
    steps: usize,
    exclusions: Vec<(&'static str, usize)>,
    seed_notes: Vec<String>,
    results: Vec<(Engine, Result<Measurement, String>)>,
}

struct Prepared {
    sha256: String,
    roster: Roster,
    raw_rows: usize,
    plan: Plan,
}

fn prepare(
    path: &Path,
    args: &Args,
    mesh_init: &OnceLock<Result<(), String>>,
) -> Result<Prepared, String> {
    let recording = Recording::from_v12_file(path).map_err(|error| error.to_string())?;
    common::validation::validate_recorded_state(&recording.ticks)?;
    let sha256 = metadata::file_sha256(path)?;
    let roster = Roster::load(path, recording.info.num_cars as usize, args)?;
    let raw_rows = recording.ticks.len();
    let plan = if args.from_first_kickoff {
        Plan::from_first_kickoff(recording.ticks, args.window_ticks())?
    } else {
        Plan::new(recording.ticks, args.window_ticks())
    };
    mesh_init
        .get_or_init(|| v3::init_at(&args.mesh_dir))
        .clone()?;
    Ok(Prepared {
        sha256,
        roster,
        raw_rows,
        plan,
    })
}

fn run_recording(
    path: &Path,
    args: &Args,
    mesh_init: &OnceLock<Result<(), String>>,
) -> Result<Report, String> {
    let Prepared {
        sha256,
        roster,
        raw_rows,
        plan,
    } = prepare(path, args, mesh_init)?;
    let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
    let bumps = confirm_seed_bumps(args, &roster, &plan, &plan.windows, &mut history);
    let confirmed = confirm_seed_hits(args, &roster, &plan, &plan.windows, &mut history);
    let contact_bumps = confirm_contact_bumps(args, &roster, &plan, &plan.windows, &mut history);
    let mut seed_notes = history.notes();
    if bumps != 0 {
        seed_notes.push(format!("bumps confirmed before frame gaps: {bumps}"));
    }
    if confirmed != 0 {
        seed_notes.push(format!(
            "extra hits confirmed from preceding steps: {confirmed}"
        ));
    }
    if contact_bumps != 0 {
        seed_notes.push(format!(
            "bump cooldowns confirmed at new contacts: {contact_bumps}"
        ));
    }
    if args.from_first_kickoff {
        seed_notes.insert(
            0,
            format!(
                "first kickoff at source row {} (native frame {})",
                plan.source_rows[0], plan.ticks[0].ball_record.physics_frame
            ),
        );
    }
    let engines = args.backend.engines();
    let results = run_in_order(engines, engines.len(), |&engine| {
        (
            engine,
            run_engine(engine, args, &roster, &plan, &history, &plan.windows, None),
        )
    });
    Ok(Report {
        sha256,
        roster,
        raw_rows,
        windows: plan.windows.len(),
        steps: plan.scored_steps(),
        exclusions: plan.exclusions().collect(),
        seed_notes,
        results,
    })
}

fn run_step_probe(
    path: &Path,
    args: &Args,
    row: usize,
    mesh_init: &OnceLock<Result<(), String>>,
) -> Result<(String, bool), String> {
    let Prepared { roster, plan, .. } = prepare(path, args, mesh_init)?;
    let window = plan.select_step_window(row)?;
    let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
    let bumps = confirm_seed_bumps(args, &roster, &plan, from_ref(&window), &mut history);
    let confirmed = confirm_seed_hits(args, &roster, &plan, from_ref(&window), &mut history);
    let contact_bumps =
        confirm_contact_bumps(args, &roster, &plan, from_ref(&window), &mut history);
    let seed_tick = &plan.ticks[window.seed];
    let target_index = window.end;
    let target_tick = &plan.ticks[target_index];
    let seed_row = plan.source_rows[window.seed];
    let target_row = plan.source_rows[target_index];
    let run_start_row = plan.source_rows[window.run_start];

    let mut out = String::new();
    writeln!(
        out,
        "RLPR step probe | {} | --step-row {row} | dodge deadzone: {} | pads: {}",
        path.display(),
        args.dodge_deadzone,
        args.pads.name()
    )
    .unwrap();

    writeln!(
        out,
        "  Seed:   source row {seed_row} | logical row {} | native frame {}",
        window.seed, seed_tick.ball_record.physics_frame
    )
    .unwrap();
    writeln!(
        out,
        "  Target: source row {target_row} | logical row {target_index} | native frame {}",
        target_tick.ball_record.physics_frame
    )
    .unwrap();
    writeln!(
        out,
        "  Run start: source row {run_start_row} | logical row {}",
        window.run_start
    )
    .unwrap();

    if bumps != 0 {
        writeln!(out, "  Bumps confirmed before the frame gap: {bumps}").unwrap();
    }
    if confirmed != 0 {
        writeln!(
            out,
            "  Seed extra hits confirmed from preceding step: {confirmed}"
        )
        .unwrap();
    }
    if contact_bumps != 0 {
        writeln!(
            out,
            "  Bump cooldowns confirmed at new contacts: {contact_bumps}"
        )
        .unwrap();
    }
    write_controls(&mut out, "Seed input history", seed_tick);
    write_controls(&mut out, "Controls for this step", target_tick);

    out.push_str("  Recorded wheel contacts (bit 0 is wheel 0):\n");
    for (slot, (seed_car, target_car)) in seed_tick
        .car_records
        .iter()
        .zip(target_tick.car_records.iter())
        .enumerate()
    {
        if !seed_car.is_available() || !target_car.is_available() {
            continue;
        }
        writeln!(
            out,
            "    car {slot}: ground {} -> {} | wheels 0b{:04b} -> 0b{:04b}",
            seed_car.is_on_ground,
            target_car.is_on_ground,
            wheel_contact_bits(seed_car),
            wheel_contact_bits(target_car)
        )
        .unwrap();
    }

    out.push_str("  Recorded impulse records:\n");
    for (slot, seed_car) in seed_tick.car_records.iter().enumerate() {
        if seed_car.is_available() {
            write_impulses(&mut out, &format!("seed car {slot}"), &seed_car.phys);
        }
    }
    for (slot, target_car) in target_tick.car_records.iter().enumerate() {
        if target_car.is_available() {
            write_impulses(&mut out, &format!("target car {slot}"), &target_car.phys);
        }
    }
    write_impulses(&mut out, "seed ball", &seed_tick.ball_record);
    write_impulses(&mut out, "target ball", &target_tick.ball_record);

    let mut complete = true;
    for &engine in args.backend.engines() {
        writeln!(out, "  {}:", engine.name()).unwrap();
        let mut callback = |index: usize, states: &[PhysState]| {
            if index == target_index {
                write_motion_diffs(&mut out, target_tick, states);
            }
        };
        let measurement = match run_engine(
            engine,
            args,
            &roster,
            &plan,
            &history,
            from_ref(&window),
            Some(&mut callback),
        ) {
            Ok(measurement) => measurement,
            Err(error) => {
                writeln!(out, "    Error: {error}").unwrap();
                complete = false;
                continue;
            }
        };
        writeln!(out, "    Boost pad input: {}", measurement.pad_inputs).unwrap();
        writeln!(out, "    Seed motion imports: {}", measurement.imports).unwrap();
        let non_finite =
            measurement.imports.non_finite_bodies + measurement.steps.non_finite_bodies;
        if non_finite > 0 {
            writeln!(
                out,
                "    Error: {non_finite} simulated bodies contain non-finite values"
            )
            .unwrap();
            complete = false;
        }
    }
    Ok((out, complete))
}

fn write_controls(out: &mut String, label: &str, tick: &TickRecord) {
    writeln!(out, "  {label} (prev_controls):").unwrap();
    for (slot, car) in tick.car_records.iter().enumerate() {
        let ControlsRecord {
            throttle,
            steer,
            pitch,
            yaw,
            roll,
            jump,
            boost,
            handbrake,
        } = car.prev_controls;
        writeln!(
            out,
            "    car {slot}: throttle {throttle} steer {steer} pitch {pitch} yaw {yaw} roll {roll} jump {jump} boost {boost} handbrake {handbrake}"
        )
        .unwrap();
    }
}

fn wheel_contact_bits(car: &CarRecord) -> u8 {
    car.wheels
        .iter()
        .enumerate()
        .fold(0u8, |bits, (index, wheel)| {
            bits | (u8::from(wheel.has_contact) << index)
        })
}

fn write_impulses(out: &mut String, label: &str, phys: &PhysRecord) {
    let records = phys.impulse_records();
    if records.is_empty() {
        writeln!(out, "    {label}: none").unwrap();
        return;
    }
    writeln!(out, "    {label}: {} record(s)", records.len()).unwrap();
    for (index, record) in records.iter().enumerate() {
        writeln!(
            out,
            "      {index}: type {:?} lin {:?} ang {:?} accum {}",
            record.impulse_type, record.lin_impulse, record.ang_impulse, record.is_accum
        )
        .unwrap();
    }
}

fn write_motion_diffs(out: &mut String, target: &TickRecord, simulated: &[PhysState]) {
    // Scoring checks the body count before it calls the probe.
    let (ball, cars) = simulated.split_last().unwrap();
    for (slot, (car, state)) in target.car_records.iter().zip(cars).enumerate() {
        write_body_diffs(out, &format!("car {slot}"), &car.phys, state);
    }
    write_body_diffs(out, "ball", &target.ball_record, ball);
}

fn write_body_diffs(out: &mut String, label: &str, truth: &PhysRecord, simulated: &PhysState) {
    let diffs = score::motion_field_diffs(truth, simulated);
    if diffs.is_empty() {
        writeln!(out, "    {label}: no differing motion fields").unwrap();
        return;
    }
    writeln!(out, "    {label}:").unwrap();
    for diff in diffs {
        writeln!(
            out,
            "      {}: recorded {:?} (0x{:08x}) simulated {:?} (0x{:08x})",
            diff.field,
            diff.recorded_value(),
            diff.recorded,
            diff.simulated_value(),
            diff.simulated
        )
        .unwrap();
    }
}

fn run_in_order<T: Sync, U: Send>(
    inputs: &[T],
    limit: usize,
    work: impl Fn(&T) -> U + Sync,
) -> Vec<U> {
    let mut output = Vec::with_capacity(inputs.len());
    for batch in inputs.chunks(limit) {
        thread::scope(|scope| {
            let jobs: Vec<_> = batch
                .iter()
                .map(|input| scope.spawn(|| work(input)))
                .collect();
            output.extend(
                jobs.into_iter()
                    .map(|job| job.join().expect("replay thread panicked")),
            );
        });
    }
    output
}

fn add_report(output: &mut String, report: Report, totals: &mut [[Count; 3]]) -> bool {
    let mut complete = true;
    let bodies = report
        .roster
        .bodies
        .iter()
        .map(|&b| common::BODY_PRESET_NAMES[b])
        .collect::<Vec<_>>();
    writeln!(output, "  SHA-256: {}", report.sha256).unwrap();
    writeln!(
        output,
        "  Bodies: {}; teams: {}",
        bodies.join(", "),
        metadata::team_names(&report.roster.teams).join(", ")
    )
    .unwrap();
    writeln!(
        output,
        "  {} rows; {} windows; {} scored transitions",
        report.raw_rows, report.windows, report.steps
    )
    .unwrap();
    write!(
        output,
        "  Excluded: {}",
        report
            .exclusions
            .iter()
            .map(|(_, count)| count)
            .sum::<usize>()
    )
    .unwrap();
    for (reason, count) in report.exclusions {
        write!(output, " | {reason}: {count}").unwrap();
    }
    output.push('\n');
    for note in report.seed_notes {
        writeln!(output, "  Seed: {note}").unwrap();
    }
    for ((engine, result), [frame_total, car_total, ball_total]) in
        report.results.into_iter().zip(totals)
    {
        let name = engine.name();
        match result {
            Ok(Measurement {
                imports,
                steps,
                pad_inputs,
            }) => {
                writeln!(output, "  {name}: {steps}").unwrap();
                writeln!(output, "    Boost pad input: {pad_inputs}").unwrap();
                writeln!(
                    output,
                    "    Exact step fields (body-ticks): {}",
                    steps.field_counts()
                )
                .unwrap();
                writeln!(output, "    Seed motion imports: {imports}").unwrap();
                for first in steps.first_mismatches() {
                    writeln!(output, "    First step mismatch: {first}").unwrap();
                }
                for first in imports.first_mismatches() {
                    writeln!(output, "    First import mismatch: {first}").unwrap();
                }
                let non_finite = imports.non_finite_bodies + steps.non_finite_bodies;
                if non_finite > 0 {
                    writeln!(
                        output,
                        "    Error: {non_finite} simulated bodies contain non-finite values"
                    )
                    .unwrap();
                    complete = false;
                }
                frame_total.merge(steps.frames);
                car_total.merge(steps.cars);
                ball_total.merge(steps.ball);
            }
            Err(error) => {
                writeln!(output, "  {name}: incomplete: {error}").unwrap();
                complete = false;
            }
        }
    }
    complete
}

fn run(mut args: Args) -> Result<bool, String> {
    let engines = args.backend.engines();
    if !matches!(args.backend, Backend::V3) && args.rocketgpu_worker.is_none() {
        return Err("--rocketgpu-worker is required with --backend rocketgpu or both".to_string());
    }
    if !(0.0..=1.0).contains(&args.dodge_deadzone) {
        return Err("--dodge-deadzone must be between 0 and 1".to_string());
    }
    if let Some(row) = args.step_row {
        let [recording] = args.rlpr_files.as_slice() else {
            return Err(
                "--step-row requires exactly one explicitly supplied recording".to_string(),
            );
        };
        let (output, complete) = run_step_probe(recording, &args, row, &OnceLock::new())?;
        print!("{output}");
        return Ok(complete);
    }
    if args.rlpr_files.is_empty() {
        let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings");
        args.rlpr_files = discover_recordings(&directory)?;
    }
    let jobs = args.jobs.map_or_else(
        || {
            let parallelism = thread::available_parallelism().map_or(1, NonZeroUsize::get);
            (parallelism / engines.len()).max(1)
        },
        NonZeroUsize::get,
    );
    let mesh_init = OnceLock::new();
    let reports = run_in_order(&args.rlpr_files, jobs, |path| {
        run_recording(path, &args, &mesh_init)
    });
    let window_description = if args.continuous {
        "one seed per uninterrupted run".to_string()
    } else {
        format!("up to {} steps per seed", args.segment_ticks)
    };
    let mut output = format!(
        "RLPR v12 exact replay | mesh dir: {} | dodge deadzone: {} | {window_description} | pads: {}\n",
        args.mesh_dir.display(),
        args.dodge_deadzone,
        args.pads.name()
    );
    let mut totals = vec![[Count::default(); 3]; engines.len()];
    let mut complete = true;
    for (path, report) in args.rlpr_files.iter().zip(reports) {
        writeln!(output, "\n{}", path.display()).unwrap();
        match report {
            Ok(report) => complete &= add_report(&mut output, report, &mut totals),
            Err(error) => {
                writeln!(output, "  Incomplete: {error}").unwrap();
                complete = false;
            }
        }
    }
    if complete && args.rlpr_files.len() > 1 {
        output.push_str("\nTotal\n");
        for (engine, [frames, cars, ball]) in engines.iter().zip(totals) {
            writeln!(
                output,
                "  {}: frames {frames}; car-ticks {cars}; ball-ticks {ball}",
                engine.name()
            )
            .unwrap();
        }
    }
    print!("{output}");
    Ok(complete)
}

fn main() -> ExitCode {
    match run(Args::parse()) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Mutex, mpsc};

    use super::*;

    #[test]
    fn partycannon_replays_kickoff_contacts_and_air_torques() {
        const ROW_AFTER_HITS: usize = 595;
        const EDGE_CONTACT_ROW: usize = 776;
        const AIR_AND_AUTO_ROLL_ROW: usize = 871;
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings/partycannon_3v3_300s.rlpr.zst");
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        let mut recording = Recording::from_v12_file(&path).unwrap();
        let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
        recording.ticks.truncate(AIR_AND_AUTO_ROLL_ROW + 1);
        let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
        v3::init();
        let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        let open_loop = run_engine(
            Engine::V3,
            &args,
            &roster,
            &plan,
            &history,
            &plan.windows,
            None,
        )
        .unwrap();
        assert_eq!(
            open_loop.steps.frames.exact,
            plan.scored_steps(),
            "{:?}",
            open_loop.steps
        );

        // A fresh seed after the ball wakes must not repeat the two hits.
        // Check the edge contact and the sum of air control and auto-roll torque
        // from fresh seeds as well.
        for (row, hits) in [
            (ROW_AFTER_HITS, 2),
            (EDGE_CONTACT_ROW, 0),
            (AIR_AND_AUTO_ROLL_ROW, 0),
        ] {
            let probe = plan.select_step_window(row).unwrap();
            let windows = from_ref(&probe);
            assert_eq!(
                confirm_seed_hits(&args, &roster, &plan, windows, &mut history),
                hits,
                "confirmed hits for the probe at row {row}"
            );
            let reseeded =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(reseeded.steps.frames.exact, 1, "{:?}", reseeded.steps);
        }
    }

    #[test]
    fn replays_fresh_checkpoints() {
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        v3::init();
        let cases: &[(_, &[_])] = &[
            (
                "partycannon_3v3_300s.rlpr.zst",
                &[
                    1942,  // Two end-wall manifolds.
                    5360,  // Seed proxies retain the pair history for a ball squeeze.
                    28116, // A contact starts a cooldown without a bump impulse.
                ],
            ),
            (
                "ripple_3v3_600s_rl278.rlpr.zst",
                &[
                    33620, // Two cars spend their gates in the seed tick.
                    41009, // Only one of two consecutive touches spends its gate.
                    62704, // The first sweep releases a mesh pair stored at the seed.
                ],
            ),
            (
                "wisp_3v3_300s.rlpr.zst",
                &[
                    4345,  // One car-to-car edge contact.
                    21051, // Confirm through a tick without an extra hit.
                    22542, // Both cars in the mutual bump have a cooldown.
                ],
            ),
        ];
        for &(filename, rows) in cases {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("recordings")
                .join(filename);
            let mut recording = Recording::from_v12_file(&path).unwrap();
            let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
            recording.ticks.truncate(rows.last().unwrap() + 1);
            let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
            let windows: Vec<_> = rows
                .iter()
                .map(|&row| {
                    let probe = plan.select_step_window(row).unwrap();
                    assert_eq!(plan.source_rows[probe.seed], row - 1, "{filename}");
                    probe
                })
                .collect();
            let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
            confirm_seed_bumps(&args, &roster, &plan, &windows, &mut history);
            confirm_seed_hits(&args, &roster, &plan, &windows, &mut history);
            confirm_contact_bumps(&args, &roster, &plan, &windows, &mut history);
            let result =
                run_engine(Engine::V3, &args, &roster, &plan, &history, &windows, None).unwrap();
            assert_eq!(
                result.steps.frames.exact,
                windows.len(),
                "{filename}: {:?}",
                result.steps
            );
        }
    }

    #[test]
    fn partycannon_replays_car_and_floor_contacts_after_a_frame_gap() {
        const SEED: usize = 5376;
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings/partycannon_3v3_300s.rlpr.zst");
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        let mut recording = Recording::from_v12_file(&path).unwrap();
        let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
        let length = args.segment_ticks.get();
        recording.ticks.truncate(SEED + length + 1);
        let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
        let window = plan
            .windows
            .iter()
            .find(|window| plan.source_rows[window.seed] == SEED)
            .unwrap();
        assert_eq!(window.seed, window.run_start);
        assert_eq!(window.end - window.seed, length);

        v3::init();
        let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        let windows = from_ref(window);
        confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
        let seed = history.seed(&plan.ticks, window.seed, window.run_start);
        assert_eq!(seed.cars[0].bump_cooldown_victim, Some(2));
        let result =
            run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
        assert_eq!(result.steps.frames.exact, length, "{:?}", result.steps);
    }

    #[test]
    fn partycannon_replays_two_car_hit_on_sleeping_ball() {
        const SEED: usize = 21511;
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings/partycannon_3v3_300s.rlpr.zst");
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        let mut recording = Recording::from_v12_file(&path).unwrap();
        let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
        let length = args.segment_ticks.get();
        recording.ticks.truncate(SEED + length + 1);
        let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
        let window = plan
            .windows
            .iter()
            .find(|window| plan.source_rows[window.seed] == SEED)
            .unwrap();
        assert_eq!(window.end - window.seed, length);

        v3::init();
        let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        let windows = from_ref(window);
        confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
        confirm_seed_hits(&args, &roster, &plan, windows, &mut history);
        let result =
            run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
        assert_eq!(result.steps.frames.exact, length, "{:?}", result.steps);
    }

    #[test]
    fn partycannon_replays_recorded_pad_credits() {
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings/partycannon_3v3_300s.rlpr.zst");
        let mut args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        let mut recording = Recording::from_v12_file(&path).unwrap();
        recording.ticks.truncate(28851);
        let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
        let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
        v3::init();
        let history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        for (seed, row) in [
            (6107, 6131),   // The simulated pickup is late.
            (28848, 28850), // The simulated pickup is early.
            (15508, 15509), // An immediate repickup supplies boost before physics.
        ] {
            let mut window = plan.select_step_window(row).unwrap();
            window.seed = plan.source_rows.binary_search(&seed).unwrap();
            let windows = from_ref(&window);
            let steps = window.end - window.seed;

            args.pads = Pads::Recorded;
            let recorded =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(recorded.pad_inputs.recorded_steps, steps);
            assert!(recorded.pad_inputs.credits > 0);
            assert_eq!(
                recorded.steps.frames.exact, steps,
                "row {row}: {:?}",
                recorded.steps
            );

            args.pads = Pads::Simulated;
            let simulated =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(simulated.pad_inputs.simulated_steps, steps);
            assert_eq!(
                simulated.steps.frames.exact,
                steps - 1,
                "row {row}: {:?}",
                simulated.steps
            );
        }
    }

    #[test]
    fn partycannon_replays_world_interactions() {
        let cases = [
            (10535, 120), // Each triangle adds its point to the retained mesh cache.
            (12144, 95),  // Two new car-car points update different retained points.
            (15450, 117), // A pad respawns under a car before it applies boost.
            (19872, 118), // A wheel ray hits a slope in the goal floor.
            (25942, 120), // A new empty floor manifold changes island order.
            (30819, 120), // A wall manifold holds its seed slot.
            (35527, 38),  // Retained goal points supply the auto-roll normal.
        ];
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("recordings/partycannon_3v3_300s.rlpr.zst");
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff", "--pads", "simulated"]);
        let mut recording = Recording::from_v12_file(&path).unwrap();
        let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
        let last_row = cases
            .iter()
            .map(|(seed, steps)| seed + steps)
            .max()
            .unwrap();
        recording.ticks.truncate(last_row + 1);
        let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();

        v3::init();
        let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        for (seed, steps) in cases {
            let mut window = *plan
                .windows
                .iter()
                .find(|window| plan.source_rows[window.seed] == seed)
                .unwrap();
            assert!(window.end - window.seed >= steps, "seed {seed}");
            window.end = window.seed + steps;
            let windows = from_ref(&window);
            confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
            confirm_seed_hits(&args, &roster, &plan, windows, &mut history);
            let result =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(
                result.steps.frames.exact, steps,
                "seed {seed}: {:?}",
                result.steps
            );
        }
    }

    #[test]
    fn replays_contact_windows() {
        let cases: &[(_, &[_])] = &[
            (
                "daizen_2v2_300s.rlpr.zst",
                &[
                    (15690, 120), // Seed pair slots control the order after a removal.
                    (26221, 120), // Keep body order and use the post-dodge speed cap.
                    (31388, 120), // A car–car manifold survives the move from the spawn poses.
                ],
            ),
            (
                "nexto_1v1_300s.rlpr.zst",
                &[
                    (7383, 120),  // Goal mesh contacts keep the island order.
                    (16969, 120), // The extra ball hit uses the tick-start quaternion.
                    (35283, 120), // Two retained ball pairs create new manifolds in native order.
                ],
            ),
            (
                "partycannon_3v3_300s.rlpr.zst",
                &[
                    (14372, 120), // Clamp the ball contact normal with the Bullet basis.
                    (17429, 120), // Check clamping on the opposite wall.
                    (27883, 120), // Add the new ball-floor point before removing stale points.
                ],
            ),
            (
                "ripple_3v3_600s_rl278.rlpr.zst",
                &[
                    (16473, 120), // Wheel drive samples speed from the snapped basis.
                    (17793, 120), // Keep the nearer hit at a triangle edge.
                    (19771, 120), // Sample capped steering speed after a wheel hit.
                    (21411, 120), // Remove an unpaired floor slot without losing mesh points.
                    (41797, 120), // World mesh panels keep their island order.
                    (44383, 120), // A car takes a wheel impulse after its own update.
                    (52089, 120), // Use the native ceiling wheel ray normal.
                    (53889, 120), // Do not clip the ray before testing the ramp seam.
                    (62624, 120), // Keep island order at a seam between world meshes.
                    (65935, 120), // A wheel reads the other car's updated velocity.
                    (66175, 120), // The solver orders ramp contacts by the native body layout.
                ],
            ),
            (
                "veai_3v3_320s_rl278.rlpr.zst",
                &[
                    (6692, 120),  // Reserve a slot when the local AABBs overlap.
                    (8616, 120),  // Predict the chassis bounds before wheel impulses.
                    (17146, 120), // A world-AABB overlap alone does not reserve a slot.
                    (19306, 120), // A dodge impulse samples the reference sine-table entry.
                    (20308, 120), // Two new chassis manifolds keep their island order.
                    (29451, 120), // Wheel steering uses the resampled forward axis.
                    (29931, 120), // Wheels use the velocity after earlier wheel impulses.
                ],
            ),
            // The car update order differs from the capture's slot order.
            ("wisp_3v3_300s.rlpr.zst", &[(34592, 120)]),
        ];
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        v3::init();
        for &(filename, windows) in cases {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("recordings")
                .join(filename);
            let mut recording = Recording::from_v12_file(&path).unwrap();
            let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
            let last_row = windows
                .iter()
                .map(|&(seed, steps)| seed + steps)
                .max()
                .unwrap();
            recording.ticks.truncate(last_row + 1);
            let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
            let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
            for &(seed, steps) in windows {
                let mut window = *plan
                    .windows
                    .iter()
                    .find(|window| plan.source_rows[window.seed] == seed)
                    .unwrap();
                assert!(window.end - window.seed >= steps, "{filename} seed {seed}");
                window.end = window.seed + steps;
                let windows = from_ref(&window);
                confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
                confirm_seed_hits(&args, &roster, &plan, windows, &mut history);
                let result =
                    run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
                assert_eq!(
                    result.steps.frames.exact, steps,
                    "{filename} seed {seed}: {:?}",
                    result.steps
                );
            }
        }
    }

    #[test]
    fn replays_uninterrupted_contact_windows() {
        let args = Args::parse_from([
            "rlpr_metric",
            "--from-first-kickoff",
            "--continuous",
            "--mesh-dir",
            concat!(env!("CARGO_MANIFEST_DIR"), "/../collision_meshes"),
        ]);
        let mesh_init = OnceLock::new();
        for (filename, seed, end) in [
            ("daizen_2v2_300s.rlpr.zst", 15450, 16198), // A retired plane pair changes later manifold order.
            ("ripple_3v3_600s_rl278.rlpr.zst", 62024, 64134), // An empty checkpoint keeps the island order.
        ] {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("recordings")
                .join(filename);
            let Prepared { roster, plan, .. } = prepare(&path, &args, &mesh_init).unwrap();
            let window = plan
                .windows
                .iter()
                .find(|window| plan.source_rows[window.seed] == seed)
                .unwrap();
            assert_eq!(window.seed, window.run_start, "{filename}");
            assert_eq!(plan.source_rows[window.end], end, "{filename}");
            let windows = from_ref(window);
            let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
            confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
            confirm_seed_hits(&args, &roster, &plan, windows, &mut history);
            confirm_contact_bumps(&args, &roster, &plan, windows, &mut history);
            let result =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(
                result.steps.frames.exact,
                window.end - window.seed,
                "{filename} seed {seed}: {:?}",
                result.steps
            );
        }
    }

    #[test]
    fn replays_from_contact_and_jump_checkpoints() {
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff", "--continuous"]);
        v3::init();
        let ripple = "ripple_3v3_600s_rl278.rlpr.zst";
        for (filename, seed, steps) in [
            ("veai_3v3_320s_rl278.rlpr.zst", 17186, 120), // The ceiling point uses a different local frame.
            ("wisp_3v3_300s.rlpr.zst", 23323, 120), // An empty goal-floor manifold affects island order.
            (ripple, 40773, 120),                   // A jump that ends on the ground stays blocked.
            (ripple, 41857, 120),                   // An empty checkpoint still has stored bounds.
            ("partycannon_3v3_300s.rlpr.zst", 21691, 120), // Two retiring world pairs change manifold order.
            (ripple, 35693, 120), // Ball contacts depend on the retained pair order.
            (ripple, 41706, 360), // A checkpoint with only car contacts keeps the island order.
        ] {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("recordings")
                .join(filename);
            let mut recording = Recording::from_v12_file(&path).unwrap();
            let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
            recording.ticks.truncate(seed + steps + 1);
            let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();

            // Start at the checkpoint under test, not at a corpus window boundary.
            let into_seed = plan.select_step_window(seed).unwrap();
            let into_end = plan.select_step_window(seed + steps).unwrap();
            assert_eq!(into_seed.run_start, into_end.run_start, "{filename}");
            assert_eq!(into_end.end - into_seed.end, steps, "{filename}");
            let window = Window {
                run_start: into_seed.run_start,
                seed: into_seed.end,
                end: into_end.end,
            };

            let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
            let windows = from_ref(&window);
            confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
            confirm_seed_hits(&args, &roster, &plan, windows, &mut history);
            confirm_contact_bumps(&args, &roster, &plan, windows, &mut history);
            let result =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(
                result.steps.frames.exact, steps,
                "{filename} seed {seed}: {:?}",
                result.steps
            );
        }
    }

    #[test]
    fn replays_simultaneous_and_recent_ball_hits() {
        let args = Args::parse_from(["rlpr_metric", "--from-first-kickoff"]);
        v3::init();
        let partycannon = "partycannon_3v3_300s.rlpr.zst";
        let cases = [
            ("nexto_1v1_300s.rlpr.zst", 5223, 120, 1), // The preceding touch also needs confirmation.
            (partycannon, 8754, 84, 0),                // Sum two extra hits in order.
            (partycannon, 27717, 48, 1), // The ball matches despite unrelated car differences.
            ("daizen_2v2_300s.rlpr.zst", 30298, 120, 0), // The hit order differs from roster order.
            ("daizen_2v2_300s.rlpr.zst", 30418, 120, 0), // Touch stamps prove both gates.
            ("ripple_3v3_600s_rl278.rlpr.zst", 33559, 120, 0), // The hit order differs from seed body order.
        ];
        for (filename, seed, steps, hits) in cases {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("recordings")
                .join(filename);
            let mut recording = Recording::from_v12_file(&path).unwrap();
            let roster = Roster::load(&path, recording.info.num_cars as usize, &args).unwrap();
            recording.ticks.truncate(seed + steps + 1);
            let plan = Plan::from_first_kickoff(recording.ticks, args.segment_ticks).unwrap();
            let window = plan
                .windows
                .iter()
                .find(|window| plan.source_rows[window.seed] == seed)
                .unwrap();
            assert_eq!(window.end - window.seed, steps, "{filename} seed {seed}");

            let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
            let windows = from_ref(window);
            confirm_seed_bumps(&args, &roster, &plan, windows, &mut history);
            assert_eq!(
                confirm_seed_hits(&args, &roster, &plan, windows, &mut history),
                hits,
                "{filename} seed {seed}"
            );
            let result =
                run_engine(Engine::V3, &args, &roster, &plan, &history, windows, None).unwrap();
            assert_eq!(
                result.steps.frames.exact, steps,
                "{filename} seed {seed}: {:?}",
                result.steps
            );
        }
    }

    #[test]
    #[ignore]
    fn trace_windows() {
        let recording = std::env::var_os("RLPR_TRACE_RECORDING")
            .unwrap_or_else(|| "partycannon_3v3_300s.rlpr.zst".into());
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("recordings")
            .join(recording);
        let mut argv = vec![
            "rlpr_metric",
            "--from-first-kickoff",
            "--mesh-dir",
            concat!(env!("CARGO_MANIFEST_DIR"), "/../collision_meshes"),
        ];
        let segment_ticks = std::env::var("RLPR_TRACE_SEGMENT_TICKS").ok();
        if let Some(ticks) = segment_ticks.as_deref() {
            argv.extend(["--segment-ticks", ticks]);
        }
        if std::env::var_os("RLPR_TRACE_CONTINUOUS").is_some() {
            argv.push("--continuous");
        }
        let args = Args::parse_from(argv);
        let Prepared { roster, plan, .. } = prepare(&path, &args, &OnceLock::new()).unwrap();
        let mut history = ReplayHistory::new(&plan.ticks, plan.kickoff_rows());
        confirm_seed_bumps(&args, &roster, &plan, &plan.windows, &mut history);
        confirm_seed_hits(&args, &roster, &plan, &plan.windows, &mut history);
        confirm_contact_bumps(&args, &roster, &plan, &plan.windows, &mut history);
        let mut backend = roster.v3_backend(args.dodge_deadzone);
        let detail = std::env::var("RLPR_TRACE_WINDOW")
            .ok()
            .map(|row| row.parse::<usize>().unwrap());
        let mut losses = Vec::new();
        for window in &plan.windows {
            let mut details = String::new();
            let mut first = true;
            let mut probe = |index: usize, states: &[PhysState]| {
                if index == window.seed || !first {
                    return;
                }
                let row = plan.source_rows[index];
                let mut score = Score::default();
                score.record(row, &plan.ticks[index], states).unwrap();
                if score.frames.exact != 0 {
                    return;
                }
                first = false;
                writeln!(details, "first mismatch at {row}").unwrap();
                write_controls(&mut details, "target controls", &plan.ticks[index]);
                write_motion_diffs(&mut details, &plan.ticks[index], states);
                for (slot, car) in plan.ticks[index].car_records.iter().enumerate() {
                    write_impulses(&mut details, &format!("target car {slot}"), &car.phys);
                }
                write_impulses(&mut details, "target ball", &plan.ticks[index].ball_record);
            };
            let seed = plan.source_rows[window.seed];
            let result = measure(
                &plan,
                &history,
                from_ref(window),
                args.pads,
                (detail == Some(seed)).then_some(&mut probe as ProbeVisitor<'_>),
                |seed, targets, credits, visit| {
                    backend.replay_window(seed, targets, credits, visit)
                },
            )
            .unwrap();
            if detail == Some(seed) {
                print!("{details}");
            }
            let loss = window.end - window.seed - result.steps.frames.exact;
            if loss != 0 {
                losses.push((
                    loss,
                    seed,
                    plan.source_rows[window.end],
                    plan.source_rows[window.run_start],
                    result.steps,
                ));
            }
        }
        losses.sort_by_key(|&(loss, seed, _, _, _)| (std::cmp::Reverse(loss), seed));
        for (loss, seed, end, start, steps) in losses {
            let diffs = steps
                .first_mismatches()
                .map(|diff| diff.to_string())
                .collect::<Vec<_>>()
                .join("; ");
            println!("loss {loss:3}, seed {seed} end {end} run start {start}: {diffs}");
        }
    }

    #[test]
    fn workers_overlap_and_results_follow_input_order() {
        let (send, receive) = mpsc::sync_channel(0);
        let receive = Mutex::new(receive);
        let output = run_in_order(&[9, 3], 2, |&value| {
            if value == 9 {
                receive
                    .lock()
                    .unwrap()
                    .recv_timeout(std::time::Duration::from_secs(2))
                    .unwrap();
            } else {
                send.send(()).unwrap();
            }
            value
        });
        assert_eq!(output, [9, 3]);
    }
}
