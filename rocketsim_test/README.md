# rocketsim_test

Use this crate to test RocketSim changes, compare simulation results with
recorded Rocket League play, and measure simulation speed. It is a workspace
test crate. It is not published to crates.io and is not required by simulation
applications.

## Before you start

- Prepare `collision_meshes/` in the workspace root. See the
  [mesh setup instructions](../README.md#prepare-the-collision-meshes).
- Run the commands below from the workspace root.
- Use a release build for speed measurements. Debug builds are not suitable
  for comparisons with release-build results.

The repository includes short test recordings under
[`tests/rl_comparison_test/test_recordings`](tests/rl_comparison_test/test_recordings)
and longer match recordings under [`recordings`](recordings). The recording
loader supports `.rlpr` files and Zstandard-compressed `.rlpr.zst` files.

## Code layout

- `src/rlpr/` decodes recorded bytes and field availability.
- `src/replay/` owns shared recorded-state restore policy. It uses the public
  simulator body and contact APIs.
- `examples/rlpr_metric/timeline.rs` selects replay windows from the capture.
- `examples/rlpr_metric/score.rs` compares body state bit for bit.
- `examples/rlpr_metric/v3/` builds shared seeds and runs the Rust backend.
- `examples/rlpr_metric/rocketgpu.rs` runs the opt-in RocketGPU worker.

## Run the tests

Run this crate's tests and example tests:

```sh
cargo test --locked -p rocketsim_test --all-targets -- --test-threads=1
```

Run the workspace checks before you submit a change:

```sh
cargo test --locked --workspace --all-targets -- --test-threads=1
cargo test --locked --workspace --doc
```

These commands test GJK/EPA for arena triangle contacts and car-to-car
demolition impact poses. No Cargo feature is required.

Use `cargo test --locked -p rocketsim --lib --no-default-features` to test the
core without the RLBot observation adapter. To omit the adapter from this
package too, test `rocketsim_test` on its own with `--no-default-features`.
Do not select other workspace packages that enable `rocketsim/rlbot` in the
same Cargo invocation.

These commands use the Rust simulator. To include the optional C++ RocketSim
comparison implementation, enable `v2`:

```sh
cargo test --locked -p rocketsim_test --all-targets --features v2 -- --test-threads=1
```

The `v2` feature requires a C++ build toolchain. Run its tests serially because
the comparison implementation uses process-global state. Workspace CI skips
`v2` because `rocketsim-rs` 0.37.0 fails to compile with GCC 11. Use GCC 13 to
test this feature.

## Compare exact physics with RLPR v12 recordings

`rlpr_metric` compares RocketSim v3 and RocketGPU with the capture, not with
each other. It accepts RLPR v12 only. Use `.rlpr` or `.rlpr.zst` files.
`stress_v2` and `stress_v3` still use their own replay rules.

Run RocketSim v3 on all `.rlpr` and `.rlpr.zst` files in [`recordings/`](recordings):

```sh
cargo run --locked --release -p rocketsim_test --example rlpr_metric
```

With no paths, the report uses filename order. Pass one or more paths to run
only those recordings, in the order given.

Use `--from-first-kickoff` after `--` to discard the opening prefix. The
first complete active row with an untouched ball after an inactive round
becomes the replay seed. If the recording has no such kickoff, the run
reports an error. The discarded rows do not contribute to seed history or
scores. The report counts the excluded transitions as `before_first_kickoff`.
`--step-row` still uses row numbers from the original recording.

To start at the first kickoff and replay without periodic checkpoints, run:

```sh
cargo run --locked --release -p rocketsim_test --example rlpr_metric -- \
  --from-first-kickoff --continuous
```

`--continuous` replaces `--segment-ticks`. It uses one seed per uninterrupted
run, not one seed for the whole match. Inactive rounds, unavailable bodies,
and missing native frames still end a run. The next complete live row seeds
again. RocketGPU supports up to 120,000 steps per window. It reports an error
if an uninterrupted run exceeds that limit.

Each bundled recording has a `<filename>.metadata.json` sidecar. The sidecar
has `schema_version: 1`, `recording_sha256`, `car_bodies`, and `car_teams`.
The team lists follow the car slots in the recording. The hash covers the
input file bytes, including compression.

For other recordings, provide a sidecar or use `--car-bodies` and
`--car-teams`. The flags override the corresponding sidecar lists. The tool
does not infer a roster.

### Run RocketGPU

Use a clean RocketGPU 1.4.1 checkout at revision
`506bb8ab02909beedaab4cf6e510e1b59254e197`. Build the optional worker with
the [exact-output harness](../tools/rocketgpu-parity/README.md) CMake project.
This build uses the portable CPU path. It does not require CUDA or ISPC.

```sh
cmake -S tools/rocketgpu-parity -B target/rlpr/rocketgpu \
  -DCMAKE_BUILD_TYPE=Release -DROCKETGPU_PARITY_CPU_COMPARISON=OFF \
  -DROCKETGPU_SOURCE_DIR=/path/to/RocketGPU
cmake --build target/rlpr/rocketgpu --target rg_rlpr_worker

cargo run --locked --release -p rocketsim_test --example rlpr_metric -- \
  --backend both --rocketgpu-worker target/rlpr/rocketgpu/rg_rlpr_worker
```

Use `--backend rocketgpu` to run RocketGPU alone. Both backends use the same
`--mesh-dir`, which defaults to `collision_meshes`. Rebuild `rg_rlpr_worker`
if the tool reports a worker protocol version mismatch.

Each backend and recording pair runs in its own thread. `--jobs` limits the
recordings in flight, not the backends within a recording. The default uses
available CPU parallelism. The tool prints after the workers finish. For
both backends, it prints RocketSim v3 first for each recording. It does not
print timings.

### Read the score

A frame matches only when every car and the ball match. A body's position,
linear velocity, angular velocity, and all nine rotation values must have the
same `f32` bits. The sign bit of zero counts. The ball counts once per frame.
The report separates exact frames, car-ticks, ball-ticks, and seed motion
imports.

Both backends use the same windows. A fresh arena starts from one captured
row. By default it steps up to 120 times on the recorded controls and pad
pickups. The seed does not score. Use `--segment-ticks 1` to test one step
from each seed, or `--continuous` to remove the step cap. A mismatch does
not end a window or change the score denominator.

A scored step needs a complete roster and one native physics-frame increment
for every body. Both rows must report an active round. Inactive rounds and
availability gaps break a window. This forgives kickoff placement and demo
respawn without predicting the spawn. The first complete live row seeds the
next window. Driving before the first kickoff hit still scores. A changed
demolition marker can label a gap, but it does not exclude live steps.

The report accounts for every incoming row transition. It lists the first car
and ball differences with the recorded row, native frame, and two bit patterns.
Invalid input, backend failure, or non-finite simulated output fails the run.
Finite mismatches are results, not errors.

### Choose the boost pad input

By default, `--pads recorded` takes boost-pad timing out of the comparison.
Both backends use changes in the captured pad counters and the recorded car
slot to identify each pickup. They add the pad amount to the simulated tank.
They do not copy the recorded tank level or motion after the seed.

An ordinary pickup adds boost after the step. If an inactive pad respawns
and grants boost in the same step, the metric applies that grant before
physics. The capture does not give the exact phase within the step.

If a step in a window lacks usable pad data, the metric simulates pads for
that whole window. The report counts the steps that use each input and the
recorded pickups applied. Use `--pads simulated` to test the simulator's own
pickup and respawn timing. This is the mode to use when comparing with older
reports that did not state the pad input.

### Inspect one step

Pass the zero-based row from a `First step mismatch` line to `--step-row`.
Supply one recording. The probe seeds from the preceding logical row and
runs one step. It keeps the recorded prefix and rejects rows that do not
score. A probe can match a row that differed in a longer window. It starts
from a fresh seed, not from the simulated state in that window.

```sh
cargo run --locked --release -p rocketsim_test --example rlpr_metric -- \
  rocketsim_test/recordings/nexto_1v1_300s.rlpr.zst --step-row 100
```

The probe reports which controls and pad input drove the step. It shows
captured wheel contacts and impulse records beside each backend's differing
motion fields. The motion and impulses of the scored target do not change
the seed or the step. Use `--backend both` and `--rocketgpu-worker` to compare
both outputs with the same capture.

To rank the windows by lost frames, run the ignored `trace_windows` test.
Set `RLPR_TRACE_RECORDING` to a bundled filename or an absolute path. The test
uses Partycannon when the variable is not set. Set `RLPR_TRACE_WINDOW` to a
seed row from the report to see the first mismatch in that window.
Set `RLPR_TRACE_SEGMENT_TICKS=1` to test a new checkpoint at each scored step.
Set `RLPR_TRACE_CONTINUOUS=1` instead to test uninterrupted runs.

```sh
RLPR_TRACE_RECORDING=daizen_2v2_300s.rlpr.zst \
  cargo test --locked --release -p rocketsim_test --example rlpr_metric \
  trace_windows -- --ignored --nocapture
```

### State a seed cannot restore

RLPR v12 is not a full physics checkpoint. Both adapters use the recorded
prior controls and wheel contacts. An empty wheel set does not request a new
wheel cast. When the capture identifies world contacts, v3 uses their recorded
normals for sticky force and auto-roll. New wheel casts still control
suspension and friction.

The adapters use captured inertia and ball sleep where supported. They infer
car timers. In windows with simulated pads, they also infer pad cooldowns.
After an observed pickup, the seed counts the pickup step toward the
cooldown. If the first usable pad counter is odd, the seed uses an upper
bound instead. This can delay a respawn.

RLPR v12 does not record the pad sample phase or the game frame duration.
The simulators use the tick midpoint in windows with simulated pads. A
pickup near a pad boundary can occur a tick earlier or later than in the
capture.

An observed flip in the prefix can identify a completed flip. An unknown
prefix cannot always distinguish it from a double jump. In v3, a seed with
an active jump hold starts with zero inactive jump time.

RocketSim v3 restores supported dynamic contact geometry and ball interpolation
state. It uses verified seed handles to order the two bodies of a dynamic
pair. Before restoring manifolds, it can restore the stored broadphase
bounds from a verified body array, even if the dispatcher has no manifolds.
The first sweep then adds and removes pairs from the seed state. If a contact
seed has no usable stored bounds, it refreshes the bounds from the seed poses.
This removes stale spawn bounds.

If the verified seed body array has the ball before all cars, v3 adds the cars
in that order. Collision bounds and wheel updates then use the captured order.
Inputs and scores still use recording slots. A car applies its jump or flip
impulse before any wheel update. A wheel on another car can change its velocity
before its wheel update.

When multiple cars hit the ball in one tick, the order of their extra
impulses can change how the sum rounds. RLPR does not record the game's car
notification order. At a checkpoint, v3 uses the verified car order from the
last observed kickoff at or before the seed. This order matches the hits in
the bundled captures even when a demolition moves a car in the body array.
If that kickoff has no verified order for the seed roster, v3 keeps the
seed body order when available. This does not change the contact solver or
wheel update order.

A verified Soccar seed can also restore manifold slots for the main floor,
goal floors, ceiling, side walls, and uniquely matched meshes. RocketSim v3
keeps those slots in the captured dispatcher order. The solver keeps the
island sort order for these seeds. A verified snapshot with only supported
dynamic manifolds, or no manifolds, also keeps the island sort order. These
seeds skip the extra mesh ordering pass that a fresh arena uses.

A mesh point needs a local anchor that rebuilds the captured world point.
If a plane uses a different local frame, v3 can convert a captured point on
the verified plane face to the RocketSim body frame. The first bounds update
removes a restored plane slot if the pair's bounds do not overlap. The next
dispatch checks the points against the current body poses.

With the captured body layout and a verified pair array, v3 restores the
relative order of existing pairs. This includes world pairs when the static
body matches one Soccar plane or mesh. If a pair is missing, v3 can still
restore the ball–car and car–car order, or the ball–car order alone. Pair
order affects which manifold slots move when a pair leaves the broadphase.
The restore does not add pairs or reorder existing manifolds. RocketGPU does
not restore these contact or interpolation fields.

The metric can read the extra-hit gate from a run of same-frame touch stamps.
The first touch after a gap spends the gate. The next consecutive touch is
blocked. The metric uses this rule only when it can verify the start of the
run and the ball does not touch the world.

For a seed with a recent touch and an unknown hit gate, RocketSim v3 can
replay the preceding step. The import must match the capture bit for bit.
After the step, the ball and each car that applied an extra hit must also
match bit for bit. The metric can check a chain of earlier steps in the same
run. A matching step without an extra hit does not break the chain. Both
adapters keep the final confirmation for the seed. This check ends at the
seed. It does not use the scored target.

The metric can also replay a step where a car starts to report a contact.
If the import and result match the capture, both adapters keep any new bump
cooldown for later seeds in the same run. A contact can start a cooldown even
if it does not apply a bump impulse. The contact flag only selects the probe.
It does not prove which car starts a cooldown.

A seed can carry a bump cooldown across one missing live physics frame.
RocketSim v3 first replays the earlier bump step and checks for an exact
match. Both adapters use the native frame count to age the confirmed
cooldown. They do not infer a bump on the missing frame or carry one across
an inactive round, a reset, or a change in car availability.

Neither adapter restores solver history or prior pad membership. Exact seed
motion does not prove that the internal state matches.

The [RocketGPU full-state suite](https://github.com/thecosmicskye/RocketGPU-fullstate-suite)
starts from internal checkpoints. Its exact counts do not predict an RLPR score.

## Measure simulation speed

Run the default six-car workload:

```sh
cargo run --release -p rocketsim_test --example stress_v3
```

The tool reports elapsed time, ticks per second (`TPS`), and ball hits. Use
`--num-cars` and `--game-mode` to select a workload. Use `--num-arenas` to step
several arenas in the same run. This option does not create worker threads.
`Arena ticks` counts the ticks stepped across all arenas. `TPS` is that
count divided by the elapsed time. Earlier generated-control output from
`stress_v2` and `stress_v3` omitted the arena multiplier when `--num-arenas`
was greater than one. The ball-only and RLPR replay paths already included it.

`stress_v3` uses the simulator default memory mode, `Balanced`. `stress_v2`
keeps `Heavy` as its default because the C++ backend does not support `Balanced`.
Compare memory modes with the same workload:

```sh
cargo run --release -p rocketsim_test --example stress_v3 -- --mem-weight-mode heavy
cargo run --release -p rocketsim_test --example stress_v3 -- --mem-weight-mode balanced
cargo run --release -p rocketsim_test --example stress_v3 -- --mem-weight-mode light
```

For a ball-only workload, pass `--num-cars 0`. This workload runs five times
as many episodes as the normal workload.

Use `stress_v2` with the `v2` feature to measure the C++ implementation:

```sh
cargo run --release -p rocketsim_test --features v2 --example stress_v2
```

### Measure recorded match input

Use the same 3v3 recording and explicit memory mode for a repeatable comparison:

```sh
cargo run --release -p rocketsim_test --example stress_v3 -- \
  --rlpr-file rocketsim_test/recordings/wisp_3v3_300s.rlpr.zst --mem-weight-mode heavy
cargo run --release -p rocketsim_test --features v2 --example stress_v2 -- \
  --rlpr-file rocketsim_test/recordings/wisp_3v3_300s.rlpr.zst --mem-weight-mode heavy
```

Replay speed measurements require six cars and Soccar. `--rlpr-file` selects
replay mode instead of the generated-input workload. The tool decodes the
recording and prepares controls before timing starts. The timed loop applies
controls, steps the simulation, and restores state at discontinuities such as
kickoffs and demolition respawns. It does not collect accuracy metrics or
inspect events.

Run each speed measurement more than once on the same machine. Keep build
options and workload settings the same. Do not compare the replay metric's
runtime with the stress tool's runtime; they measure different work.

## Troubleshooting

- **Mesh initialization fails:** Check the workspace `collision_meshes/`
  directory. Provide complete, compatible mesh sets before you run the tests.
- **The C++ build fails:** Install a C++ build toolchain, or omit `--features v2`
  if you only need the Rust implementation.
- **All-feature tests fail only in parallel:** Rerun with `--test-threads=1`.
- **A recording cannot be loaded:** Check its path and file format. Use
  `rlpr_metric --help` through `cargo run` for the supported command options.
- **A measurement differs from the README:** Check the machine, build profile,
  memory mode, number of cars, and workload before you compare results.
