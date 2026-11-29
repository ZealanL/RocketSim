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

## Compare SAT and GJK in one run

Run this command from the RocketSim root:

```sh
uv run --no-project tools/rocketgpu-parity/matrix.py \
  --reference-source /path/to/RocketGPU \
  --mesh-dir /path/to/collision_meshes \
  --out target/rocketgpu-parity/matrix/local
```

The runner builds the pinned reference and two release Rust workers. The
SAT worker uses the default collision path. The GJK worker adds
`box-triangle-gjk`. Both builds keep the default Cargo features. The runner
uses one scenario file and one reference trace for both workers in each case.

Read the **Bit-perfect car physics** scores in the console or `REPORT.md`.
One car tick passes only when all 18 pose and motion values match bit for bit.
The score excludes the ball and tick 0. Each stepped car tick has equal weight.
The report shows scores for the mesh cases, the fresh one-tick mesh probes,
and all cases. A failed run makes its score `incomplete`.

The mesh score counts every step in a mesh case, not just contact steps.
Differences can carry forward from earlier steps or from import. Use the
fresh one-tick probes to see results without earlier solver history. These
scores count exact matches. They do not measure the size of an error.

The report also shows strict all-field results and the first differing field
for each build pair. Read `sat/manifest.json` and `gjk/manifest.json` for raw
bits, field counts, binary hashes, and build features. The `scenarios/` and
`reference/` directories hold the shared inputs and traces.

- Repeat `--scenario NAME` to select cases. List names with
  `compare.py list --extended`.
- Omit `--out` to use a timestamped directory. An explicit output directory
  must not exist. `--build-dir` sets the separate build cache directory.
- Add `--allow-mismatch` to collect results without failing on bit
  differences. Worker failures, invalid traces, and failed reference
  coverage checks still fail the command.

The matrix runs each selected case for its full length. It does not skip
Soccar cases when meshes are missing.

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
  --features rocketgpu-parity,box-triangle-gjk \
  --target-dir target/rocketgpu-parity/rust-target
```

The `rocketgpu-parity` marker feature enables the example and selects no
simulation code. The runner adds this feature to its own Cargo command.
Engine-style scalar math is unconditional. For bit-level investigations,
start with `--rust-features box-triangle-gjk`. This selects GJK/EPA for arena
triangle contacts and demolition impact poses. Omit `--rust-features` to
compare with SAT, the default.

---

## Capture or compare one build

Capture a baseline with the two binaries:

```sh
uv run --no-project tools/rocketgpu-parity/compare.py capture --force \
  --no-build-rust \
  --reference-source /path/to/RocketGPU \
  --reference-bin target/rocketgpu-parity/reference-build/rg_parity_reference \
  --rust-bin target/rocketgpu-parity/rust-target/release/examples/rocketgpu_parity \
  --rust-features box-triangle-gjk \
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
  --rust-features box-triangle-gjk \
  --mesh-dir /path/to/collision_meshes \
  --require-soccar \
  --out target/rocketgpu-parity/runs/gate
```

`compare` always uses the strict status. It returns status 1 on any difference
or error. It rejects a baseline that used a different reference revision,
unless `--allow-unpinned-reference` is set. Pass the same `--rust-features`
value to `compare` that the baseline used. `compare` compares the current
candidate with the saved reference and with the saved candidate.

Add `--extended` to `capture`, `compare`, or `write` to select the same cases
as the matrix. These commands use only the smoke cases by default.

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

Reference coverage checks require contact at specific ticks and check the
contact direction. They distinguish sloped mesh contacts from analytic plane
contacts. The comparison still checks all candidate fields at all ticks.

These cases are synthetic. They do not measure accuracy against recorded play
or cover every contact shape and state.

Use `compare.py list --extended` to print the full case list, with modes, tick
counts, and car counts.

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
- `compare.py`
- `matrix.py`
- `rg_parity_reference.cpp`
- `test_compare.py`
- `rocketsim_test/examples/rocketgpu_parity.rs`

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
Cargo feature forwarding, reference pinning, and manifest feature provenance.
