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
    fmt::Write as _,
    fs,
    num::NonZeroUsize,
    path::{Path, PathBuf},
    process::ExitCode,
    sync::OnceLock,
    thread,
};

use clap::{Parser, ValueEnum};
use rocketsim::{PhysState, Team};
use rocketsim_test::rlpr::{Recording, tick_record::TickRecord};
use score::{Count, Score};
use timeline::Plan;
use v3::{ReplayHistory, ReplaySeed};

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

    /// Maximum number of steps per seed. Use 1 for a one-step probe.
    #[arg(long, default_value = "120")]
    segment_ticks: NonZeroUsize,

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
}

#[derive(Default)]
struct Measurement {
    imports: Score,
    steps: Score,
}

fn measure(
    plan: &Plan,
    history: &ReplayHistory,
    mut replay: impl FnMut(
        &ReplaySeed<'_>,
        &[&TickRecord],
        &mut dyn FnMut(&[PhysState]) -> Result<(), String>,
    ) -> Result<(), String>,
) -> Result<Measurement, String> {
    let mut result = Measurement::default();
    let mut targets = Vec::new();
    for window in &plan.windows {
        let seed = history.seed(&plan.ticks, window.seed, window.run_start);
        targets.clear();
        targets.extend(&plan.ticks[window.seed + 1..=window.end]);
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
            index += 1;
            Ok(())
        };
        let seed_row = plan.source_rows[window.seed];
        replay(&seed, &targets, &mut visit)
            .map_err(|error| format!("window seeded at row {seed_row}: {error}"))?;
        if index != window.end + 1 {
            return Err(format!(
                "window seeded at row {seed_row}: backend returned too few frames"
            ));
        }
    }
    Ok(result)
}

fn run_engine(
    engine: Engine,
    args: &Args,
    roster: &Roster,
    plan: &Plan,
    history: &ReplayHistory,
) -> Result<Measurement, String> {
    if plan.windows.is_empty() {
        return Ok(Measurement::default());
    }
    match engine {
        Engine::V3 => {
            let mut arena = v3::V3Backend::with_dodge_deadzone(args.dodge_deadzone);
            arena.set_bodies(&roster.bodies);
            arena.set_teams(&roster.teams);
            measure(plan, history, |seed, targets, visit| {
                arena.replay_window(seed, targets, visit)
            })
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
            let result = measure(plan, history, |seed, targets, visit| {
                worker.replay_window(seed, targets, visit)
            })?;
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

fn run_recording(
    path: &Path,
    args: &Args,
    mesh_init: &OnceLock<Result<(), String>>,
) -> Result<Report, String> {
    let recording = Recording::from_v12_file(path).map_err(|error| error.to_string())?;
    common::validation::validate_recorded_state(&recording.ticks)?;
    let sha256 = metadata::file_sha256(path)?;
    let roster = Roster::load(path, recording.info.num_cars as usize, args)?;
    let raw_rows = recording.ticks.len();
    let plan = Plan::new(recording.ticks, args.segment_ticks);
    mesh_init
        .get_or_init(|| v3::init_at(&args.mesh_dir))
        .clone()?;
    let history = ReplayHistory::new(&plan.ticks);
    let engines = args.backend.engines();
    let results = run_in_order(engines, engines.len(), |&engine| {
        (engine, run_engine(engine, args, &roster, &plan, &history))
    });
    Ok(Report {
        sha256,
        roster,
        raw_rows,
        windows: plan.windows.len(),
        steps: plan.scored_steps(),
        exclusions: plan.exclusions().collect(),
        seed_notes: history.notes(),
        results,
    })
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
            Ok(Measurement { imports, steps }) => {
                writeln!(output, "  {name}: {steps}").unwrap();
                writeln!(
                    output,
                    "    Exact step fields (body-ticks): {}",
                    steps.field_counts()
                )
                .unwrap();
                writeln!(output, "    Seed imports: {imports}").unwrap();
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
    let mut output = format!(
        "RLPR v12 exact replay | mesh dir: {} | dodge deadzone: {} | up to {} steps per seed\n",
        args.mesh_dir.display(),
        args.dodge_deadzone,
        args.segment_ticks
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
