# RocketSim and RocketGPU exact-output harness

`tools/rocketgpu-parity/` compares the public output of the RocketSim Rust
crate with the public output of the MIT RocketGPU CPU implementation.

The harness is opt-in. Default Cargo test, check, package, and CI targets do
not build it. It does not clone or fetch RocketGPU, collision meshes, or
recorded game data. It does not use the AGPL `RocketGPU-fullstate-suite`.

The harness makes no equality claim. It reports the fields that differ, bit for
bit.

---

## Version pin

The reference is RocketGPU 1.4.1 at revision
`506bb8ab02909beedaab4cf6e510e1b59254e197`.

The runner reads `git HEAD` from the supplied checkout. A different revision or
a change to a tracked reference file blocks a reference build.
`--allow-unpinned-reference` permits an intentional comparison with another
revision. A supplied `--reference-bin` is not verified against the checkout. The
manifest records it as `supplied`.

The strict fixture build disables CUDA, ISPC, native CPU tuning, and PGO. Do not
use `ROCKETGPU_PARITY_CPU_COMPARISON=ON` or `--native-sse-math` for fixture
traces. Those options select a different CPU path.

---

## Prerequisites

- Rust and Cargo.
- CMake 3.21 or later.
- A C++17 compiler.
- A clean RocketGPU checkout at the pinned revision.
- Collision meshes. The Soccar scenarios need a root with a `soccar/`
  directory.

The caller supplies the RocketGPU checkout and the mesh root. The Rust build
uses `--locked`.

---

## Build one Rust worker

Use these commands for a single-build capture. Run them from the RocketSim
root. Use a clean local checkout at the pin and an explicit mesh root.

Check the pin:

```sh
git -C /path/to/RocketGPU rev-parse HEAD
git -C /path/to/RocketGPU status --porcelain --untracked-files=no
```

The first command must print the pinned revision. The second command must print
nothing.

Build the C++ reference:

```sh
cmake -S tools/rocketgpu-parity -B target/rocketgpu-parity/reference-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DROCKETGPU_PARITY_CPU_COMPARISON=OFF \
  -DROCKETGPU_SOURCE_DIR=/path/to/RocketGPU
cmake --build target/rocketgpu-parity/reference-build -j 16
```

Build the Rust worker:

```sh
cargo build --locked --release -p rocketsim_test --example rocketgpu_parity \
  --features rocketgpu-parity \
  --target-dir target/rocketgpu-parity/rust-target
```

The `rocketgpu-parity` marker feature enables the example and selects no
simulation code. The runner adds this feature to its own Cargo command.
The Rust worker uses GJK/EPA for arena triangle contacts and demolition impact
poses without a collision feature.

---

## Capture or compare one build

Capture a baseline with the two binaries:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture --force \
  --no-build-rust \
  --reference-source /path/to/RocketGPU \
  --reference-bin target/rocketgpu-parity/reference-build/rg_parity_reference \
  --rust-bin target/rocketgpu-parity/rust-target/release/examples/rocketgpu_parity \
  --mesh-dir /path/to/collision_meshes \
  --require-soccar \
  --out target/rocketgpu-parity/baseline
```

Omit `--no-build-rust` and `--rust-bin` to let the runner build the Rust
worker. Add `--build-reference` to let the runner build the C++ reference.
`--force` replaces an existing capture only when the directory contains
`manifest.json` and a `reference/` trace directory.

The command returns status 1 when any field differs. This is the expected result
for a comparison with differences. Add `--allow-mismatch` to record a baseline
that has bit differences. `--allow-mismatch` still returns status 1 for a run
error, a missing or extra record, a schema mismatch, or a failed coverage check.

Compare a later build with the saved baseline:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py compare \
  --baseline target/rocketgpu-parity/baseline \
  --reference-source /path/to/RocketGPU \
  --mesh-dir /path/to/collision_meshes \
  --require-soccar \
  --out target/rocketgpu-parity/runs/gate
```

`compare` always uses the strict status. It returns status 1 on any difference
or error. It rejects a baseline that used a different reference revision,
unless `--allow-unpinned-reference` is set. Pass the same `--rust-features`
value to `compare` that the baseline used. `compare` compares the current
candidate with the saved reference and with the saved candidate.

Use the same suite tier for capture and comparison. Select it on `capture`,
`compare`, `list`, or `write`:

| Option | Cases | Coverage |
| --- | ---: | --- |
| None | 21 | Smoke cases |
| `--extended` | 42 | Smoke, mesh, demolition, and control cases |
| `--comprehensive` | 88 | Extended cases plus ball contacts, car-state boundaries, interactions, and Heatseeker |
| `--comprehensive --snowday-diagnostics` | 91 | The 88 strict cases plus three Snowday diagnostics outside the supported scope |

`--comprehensive` runs 88 strict cases. Snowday is outside the supported parity
scope. Add `--snowday-diagnostics` to run the three Snowday cases too. The
comparison stays strict. A Snowday mismatch is a real difference, not an
accepted result.

Use `compare.py traces` to compare two existing trace files.

### Run the comprehensive suite

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture --comprehensive \
  --reference-source /path/to/RocketGPU --build-reference \
  --mesh-dir /path/to/collision_meshes --require-soccar \
  --match-reference-goal-order --out target/rocketgpu-parity/comprehensive
```

Use the goal-order flag to compare the same geometry. Omit it to test the
RocketSim default geometry. The comprehensive tier refuses to skip cases
when the meshes are missing. It also refuses to truncate selected cases with
`--max-ticks`. Use `list --comprehensive` to find names. Repeat `--scenario`
to run a smaller set at full length.

A Snowday name is not in the default suite. Select it only with
`--snowday-diagnostics`. For example:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture \
  --comprehensive --snowday-diagnostics \
  --reference-source /path/to/RocketGPU --build-reference \
  --mesh-dir /path/to/collision_meshes --require-soccar \
  --out target/rocketgpu-parity/snowday-diagnostics
```

The runner marks the group as `Snowday diagnostics (unsupported)`. The report
shows `unsupported` in the scope column for each of those cases. Exit status
and bit rules stay the same as the strict tier.

---

## Match the pinned goal vertex order

RocketSim uses built-in local coordinates for the four verified Soccar goal
files. Its default order preserves the world geometry in those files.
RocketGPU 1.4.1 uses a different Y order for the two halves of each goal.
This changes the backboard collision, so the strict suite reports a difference
with default RocketSim geometry.

Use `--match-reference-goal-order` to reproduce that order in the Rust test
worker. It uses the built-in table and your normal `.cmf` files. It does not
require a local-frame export or change RocketSim's default geometry.

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture --extended \
  --reference-source /path/to/RocketGPU --build-reference \
  --mesh-dir /path/to/collision_meshes --require-soccar \
  --match-reference-goal-order --out target/rocketgpu-parity/pinned-goal-order
```

### Verify the order independently

Use `--export-local-frames` **instead of** `--match-reference-goal-order` to
check the pinned order independently. The flag builds `rg_local_frames` from
the pinned RocketGPU checkout. The exporter reads the pinned loader output
and writes an exact local frame file under the run directory.

`--export-local-frames` requires:

- `--build-reference`.
- A verified pinned RocketGPU checkout.
- `--mesh-dir` with a `soccar/` directory.

Run the extended suite with the exported goal frames. Compare its traces
with a `--match-reference-goal-order` run to check the built-in coordinates:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture --extended \
  --reference-source /path/to/RocketGPU --build-reference \
  --mesh-dir /path/to/collision_meshes --require-soccar --export-local-frames \
  --out target/rocketgpu-parity/exact-local-frames
```

The runner adds `--local-frames FILE` to the Rust candidate only. The C++
reference uses the same frames from its own loader.

The generated file is `local_frames.rgsl` under the run directory. It is not
tracked. Do not commit it.

The file uses this whitespace text contract:

```text
RSLOCAL 1
component FILENAME TRIANGLE_COUNT VERTEX_COUNT TX_BITS TY_BITS TZ_BITS
<VERTEX_COUNT triples of decimal u32 bits>
...
end
```

The exporter requires four goal components. It checks that every local
triangle corner maps to one consistent `.cmf` vertex index. The component
names are the simple `.cmf` basenames. The file ends after `end`.

The manifest records the file SHA-256, the exporter SHA-256, the reference
revision, and the input Soccar `.cmf` digests. `REPORT.md` records the path and
provenance. The flag does not change the strict gate or the scenario set.

---

## Bit-perfect car physics score

`capture` and `compare` print a **Bit-perfect car physics** score. The score
also appears in `REPORT.md`. A car tick is bit-perfect only when all 18
position, rotation, linear velocity, and angular velocity values match. The
score excludes the ball and the tick 0 import. Each stepped car tick has equal
weight.

The score has three scopes:

- All scenarios.
- Mesh scenarios.
- Fresh one-tick mesh probes.

The mesh score counts every step in a mesh case, not only contact steps. A
difference in an earlier step or in the import can change a later step. The
fresh probes start a new arena and step once near impact. They show results
without earlier solver history. The mesh scopes need `--extended` cases.

A failed run makes its score `incomplete`. A scope with no stepped car ticks
shows `n/a`. The score is a count of exact matches. It does not measure the
size of a difference.

---

## Status and bit rules

Every compared value is a raw bit pattern. The comparison has no tolerance.
`0x00000000` (+0.0) and `0x80000000` (-0.0) differ. A NaN payload difference
also differs.

The comparator reports these stages:

- Tick 0 is the import stage. Each program writes the input state back out.
- Ticks 1 and later are the stepping stage.
- A physical body-tick is exact when all pose and motion fields match.

The all-state comparison includes every field at every tick, including tick 0.
The physical body-tick line is an additional summary. It never removes a field
from the all-state comparison.

When the runner compares a scenario, it requires one ball record and one record
for each car at every tick. The comparator rejects a record missing on one
side, a record extra on one side, a duplicate record, a schema mismatch, an
invalid bit width, and a malformed line. The `traces` command uses the same
parser and bit comparison, but it does not know the expected record set. The
runner runs a coverage check only when `--max-ticks` includes the check tick.

---

## Coverage

The smoke cases cover:

- TheVoid free motion and ball drag.
- A rotating car, air controls, and boost.
- Over-speed linear and angular velocity.
- Soccar ground coast, drive, boost, and jump.
- `no_ball_rot=1` ball behavior. The Rust worker selects
  `BallRotationMode::Locked` so that orientation quantization still applies.
- Tiny controls that quantize to zero.
- Psyclops (three-wheel) full stick with auto-flip.
- A side-wall rebound and an off-center car hit on the ball.
- Two-car bumps and demos, including a jump on the first active respawn tick.
- A small boost-pad pickup and boost drain through depletion.

The car fields include pose, rotation, velocity, angular velocity, controls,
jump and flip state, air time, boost, handbrake, supersonic state, bump and demo
state, respawn timer, ground and wheel contact, world contact, and previous
controls. The ball fields include pose, rotation, velocity, and angular
velocity.

The extended cases add:

- Continuous Soccar car contacts on the lower ramp, the side-wall seam, the
  upper wall, the rotated corner, and the goal backboard. The backboard case
  also checks separation and retention of the last normal.
- A three-car mesh run, a four-car bump chain, and a 45-degree demolition.
- Steering, handbrake, reversal, jump release, flip, and prior-input edges.
- Eight fresh one-tick mesh probes across all seven body presets. Each probe
  starts a new arena. It steps once near impact without earlier solver history.

The comprehensive cases add:

- Ball floor and ceiling contacts, signed wall rebounds, corner and goal
  contacts, spin transfer, and a long roll.
- Ground and aerial ball hits, ball pinches, and simultaneous car contacts.
- All seven presets under ground and air controls. Dodge direction and
  cancellation, jump and supersonic boundaries, pitch lock after a flip
  activity change, and nondefault imported state.
- Big-pad pickup and small-pad refill through observed car boost. Eight-car
  contact and fixed-seed runs with mixed controls.
- Heatseeker flight after a hit and a wall rebound. These cases use the Soccar
  mesh set.

The Snowday diagnostics add:

- Puck fall, floor bounce, side-wall impact, and rolling motion.

RocketGPU is accurate for Soccar and Heatseeker. RocketSim keeps the native
Snowday convex-hull puck. The two shapes do not agree. The harness therefore
treats Snowday as out of the supported parity scope. The diagnostics run only
with `--snowday-diagnostics`, and their mismatches stay strict.

Reference coverage checks confirm the intended behavior at specified ticks.
For example, a wall bounce must reverse the normal component of velocity.
Both traces must contain the full worker schema and every expected record.
The strict comparison checks all fields at all ticks, including tick 0.
`REPORT.md` gives exact counts by group and the first difference in each case.

These cases are synthetic. They do not measure accuracy against recorded play
or cover every shape and state. Use `compare.py list --comprehensive` to print
all cases, with modes, tick counts, and car counts.

---

## Limits

- The scenarios start with no world contact. The car trace records the
  contact flag and the last normal when that flag is false.
- The Rust public API has no separate "known" flag for `last_extra_hit_tick`. A
  scenario must not set a tick without `has_last_extra_hit_tick`.
- RocketGPU has no wheel-contact-normal input on this path. Both programs use
  the default.
- RocketGPU compat ignores `Arena::SetRespawnRngSeed`. A respawn pose can
  differ. The harness does not exercise a kickoff reset.
- The harness compares the public boost amount after a pad pickup. It does not
  compare pad cooldowns, overlap order, or event records.
- The RocketGPU compat arena loads Soccar collision meshes even for TheVoid.
  Pass `--mesh-dir` for every scenario.
- The harness does not compare ball hit info, last-hit car ID, ball activation
  state, or the ball deactivation timer. The two public ball states do not share
  those fields.
- The pinned compatibility API does not load Hoops or Dropshot arenas. The
  workers use scenario version 3 for Heatseeker and Snowday. The original
  Soccar and TheVoid cases keep version 2. Rebuild both workers for version 3.
- RocketGPU is accurate for Soccar and Heatseeker. RocketSim keeps the native
  Snowday convex-hull puck. Snowday is a diagnostic mode, not a supported
  parity mode. Use `--snowday-diagnostics` to run it. The harness does not
  change the Snowday shape and does not relax the comparison.
- `--export-local-frames` covers the Soccar goal components. It does not create
  frames for Hoops, Dropshot, or custom meshes.
- The local-frame file is generated from the caller's assets. A successful run
  is not a general parity claim.
- A body preset uses each implementation's native definition. A preset
  difference is a public behavior difference. It is not a harness defect.
- The C++ reference calls POSIX `setenv`. The harness targets a Linux-like host.

The body preset enum is:

```text
0 Octane, 1 Dominus, 2 Plank, 3 Breakout, 4 Hybrid, 5 Merc, 6 Psyclops
```

---

## Artifact boundary

The committed harness is:

- `README.md`
- `.gitignore`
- `CMakeLists.txt`
- `compare.py` and `scenario_input.py`
- `ball_cases.py`, `car_cases.py`, `interaction_cases.py`, and `mode_cases.py`
- `rg_local_frames.cpp`
- `rg_parity_reference.cpp`
- `test_compare.py`
- `rocketsim_test/examples/rocketgpu_parity.rs`
- `rocketsim_test/examples/rocketgpu_parity/local_frames.rs`

The example needs its marker feature in `rocketsim_test/Cargo.toml`. That file
is outside this directory.

Generated results go under `target/rocketgpu-parity/`. They include scenario
files, traces, binaries, build trees, `manifest.json`, and `REPORT.md`. Do not
commit them. The runner refuses an `--out` path under `tools/`.

Local analysis reports and probe directories are not harness inputs. They are
not part of the committed harness.

---

## Public state and external suite

Both programs use only public state:

- The Rust worker uses the public `rocketsim` arena API to seed car and ball
  state, set controls, and step one tick.
- The C++ reference uses the RocketGPU compat API: `Car::GetStateV3`,
  `Car::SetStateV3`, `Ball::GetState`, and `Ball::SetState`.

The harness does not read or write internal physics fields.

RocketGPU and RocketSim are MIT licensed. The harness contains no copied
RocketGPU source.

The AGPL `RocketGPU-fullstate-suite` is a separate project. The harness does not
run, fetch, or require it. It is not the reference for this comparison.

---

## Traces and self-tests

Compare two saved traces without running either program:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py traces REF.trace CAND.trace
```

Run the comparator self-tests:

```sh
uv run --no-project tools/rocketgpu-parity/test_compare.py
```

The tests cover signed zero, malformed traces, missing records, schema
mismatches, reference coverage checks, shared reference runs, worker failures,
weighted car-tick scores, Cargo feature forwarding, reference pinning, and
manifest feature provenance.
