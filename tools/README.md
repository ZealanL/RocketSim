# Viewer review tools

Use these tools to review viewer screenshots and test input integration.
The standalone `input-control-probe` crate receives viewer controls and
applies them to a test simulation. These tools are for maintainers.
Applications do not need them to run the viewer.

## Requirements

Run the commands from the workspace root. First
[prepare the collision meshes](../README.md#prepare-the-collision-meshes)
for the test simulation.

Screenshot and input review require:

- Linux and access to a desktop display for Xephyr.
- `Xephyr`, `xwininfo`, and `xwd`. Distribution packages include
  `xserver-xephyr`, `x11-utils`, and `x11-apps` on Debian or Ubuntu.
- Python 3.12 or later, Pillow (`PIL`), and NumPy.
- The X11 and XTest shared libraries: `libX11.so.6` and `libXtst.so.6`.

Virtual controller tests also need the Python `evdev` package and permission
to create a uinput device. Configure uinput access before you use
`--controller`. Do not change permissions on host input devices or take
exclusive control of those devices.

Build the probe and viewer from the same checkout. Version 0.4 uses protocol
version 1. The viewer listens on loopback by default. Its protocol has no
authentication. Keep test connections on a trusted machine.

## Review retained debug rendering

Build the viewer and the debug example from the workspace root:

```sh
cargo build --release -p rocketsim_viewer --bin rocketsim-viewer
cargo build --release -p rocketsim_vis --example debug_render
```

The small CLI driver uses scene builders in
`rocketsim_vis/examples/support/debug_render/`. Each package keeps its own
photo fixture under `examples/support/photo.rs`. The examples do not include
source files from another package. The simulation package has no GUI dependency.

Run the review harness in showcase and stress modes:

```sh
python3 tools/debug-render-review.py --only showcase --only stress \
  --viewer-arg=--no-menu
```

The harness runs `wire`, `solid`, `showcase`, or `stress` mode. `--only MODE`
can be repeated. The wire and solid modes require `--obj PATH` with a local
ZeroTwo model file:

```sh
python3 tools/debug-render-review.py --obj /path/to/ZeroTwo.obj \
  --only wire --only solid --static --viewer-arg=--no-menu
```

The ZeroTwo model is user-local input. The repository does not include the
model or a derived asset because its license is unknown. The procedural showcase uses original code and no third-party assets. Do not
check in the user-local OBJ file or any derived mesh data. Use `--static` to keep
the selected scene static. Use `--viewer-arg=ARG` to pass a viewer option;
for example, `--viewer-arg=--no-menu` starts with the menu closed. The harness
also requests `--debug-stats PATH` and saves captures and logs under
`target/input-review/debug-render`. It hides the simulation ball by default
so that the ball does not intersect the debug model. Pass `--show-ball` to
include the ball in a capture.

Pass `--drive` to capture debug geometry in a Soccar arena with a drivable
Octane. This mode keeps the ball visible and requires Soccar collision
meshes:

```sh
python3 tools/debug-render-review.py --only showcase --drive --static
```

For interactive driving, run the example directly. Omit `--seconds` to keep
it running. Press `1` to drive or `F` for free camera:

```sh
cargo run --locked --release -p rocketsim_vis --example debug_render -- \
  --drive --mode showcase
```

## Run the headless debug-render benchmark

This optional Linux benchmark measures the retained `DebugGl` renderer with a
surfaceless EGL pbuffer. The normal viewer build does not need EGL development
libraries. Install EGL development libraries only if you build this optional
`debug-bench` feature.

Build and run the cached-geometry benchmark:

```sh
cargo run --locked --release -p rocketsim_viewer \
  --features debug-bench --bin debug-render-bench -- \
  --lines 100000 --points 10000 --instances 5000 \
  --frames 240 --warmup 60 \
  --output target/input-review/debug-render/native-cached.png \
  --json target/input-review/debug-render/native-cached.json
```

Run the same workload with geometry rebuilt each frame. Use different output
paths:

```sh
cargo run --locked --release -p rocketsim_viewer \
  --features debug-bench --bin debug-render-bench -- \
  --lines 100000 --points 10000 --instances 5000 \
  --frames 240 --warmup 60 --rebuild \
  --output target/input-review/debug-render/native-rebuild.png \
  --json target/input-review/debug-render/native-rebuild.json
```

Pass `--output PATH` to save a PNG and `--json PATH` to save a report.
Without either option, the benchmark writes no files.

The benchmark uses `gl.finish()` for controlled timing. It is a renderer-only
test. It is not full-viewer FPS or a comparison with RLBot. Both modes use the
same geometry and produce the same pixels. The benchmark checks that all
readback alpha values are 255. A Xephyr capture with llvmpipe does not give
native GPU timings.

One observed run used an AMD Radeon 780M with radeonsi, Mesa 25.2.8, OpenGL
4.6, a 1280x720 pbuffer, and no MSAA. It used 60 warmup frames and 240 measured
frames. The workload contained 100,000 line segments, 10,000 points, 5,000
instances, and 30 draw calls.

| Mode | CPU mean | GPU mean | Completion wall mean | Upload after warmup |
| --- | ---: | ---: | ---: | ---: |
| Cached geometry | 0.026 ms | 0.349 ms | 0.734 ms | 0 bytes |
| Rebuild geometry | 1.474 ms | 0.723 ms | 3.400 ms | 1,468,800,000 bytes total (6.12 MB/frame) |

These values are one machine's result. They are not a performance guarantee.
A separate readback comparison confirmed identical pixels for cached and
rebuilt geometry.

### Check debug depth and transparency

Run the small GPU regression scenes on a surfaceless EGL driver:

```sh
cargo run --locked --release -p rocketsim_viewer \
  --features debug-bench --bin debug-render-bench -- \
  --check-ordering --output target/input-review/debug-render/ordering.png
```

The checks cover mixed opaque and translucent instances, translucent source
order, camera reversal, and depth-tested versus always-visible lines. They
also check ribbon joins, round line caps, ribbon depth occlusion, arena
cutaways, and debug visibility. The visibility check covers cached assets,
updates and removal while hidden, and reconnect. The fixtures check
framebuffer alpha and OpenGL errors.

Run the trail and X-ray overlap test on Linux:

```sh
cargo test --locked -p rocketsim_viewer --features debug-bench \
  --test line_xray_visibility
```

Translucent effect lines must not hide X-ray drawings. Opaque geometry must
still hide the effect lines. Set `ROCKETSIM_XRAY_CAPTURE_DIR` to save the test
images.

### Compare few and many debug groups

Use this workload to measure the cost of independent retained groups. Both
variants draw the same items. Only the group count changes.

```sh
cargo run --locked --release -p rocketsim_viewer \
  --features debug-bench --bin debug-render-bench -- \
  --many-groups --groups-few 2 --groups-many 64 \
  --group-instances 1024 --group-lines 1024 \
  --frames 240 --warmup 60 \
  --group-dir target/input-review/many-groups
```

If the EGL development symlink is outside the default linker path, set
`LIBRARY_PATH` to the directory that contains `libEGL.so`.

The workload contains 1,024 opaque quad instances and 1,024 line segments.
Every line endpoint has an explicit ball anchor. The renderer packs and
uploads the anchored segments again on each frame. The few run uses 2 groups.
The many run uses 64 groups. Both runs draw the same items at the same world
positions with the same mesh, tint, line color, and line width. The camera and
the ball anchor move with the frame index.

Each variant runs its warmup frames and then its measured frames. The tool
times asset sync, `begin_frame`, and the draw phases separately. It records
draw calls and upload bytes from the renderer statistics. Upload bytes are
counted per frame after warmup. A `GL_TIME_ELAPSED` query around the draw
phases gives one GPU sample per measured frame. The tool calls `gl.finish()`
after each measured frame. This bounds the queue and serializes frames, so the
GPU value is per frame and not a pipelined throughput value.

After the timed frames, the tool renders both variants again at every measured
pose. It compares the RGBA readbacks byte for byte. A difference stops the run
and saves both images. Pass `--verify-stride N` to check every Nth pose. Pass
`--verify-stride 0` to skip the comparison.

The default layout keeps 360 units between opaque quad cells and 320 units
between line cells. This separation keeps projected cells apart for the fixed
camera path. A closed mesh failed this check intermittently: its front and
back faces tie in depth at the silhouette, and the winner can change. The
workload uses flat quads for this reason. A denser line grid also produced
one-channel differences at some poses because line edges overlapped in screen
space. The verification pass found both cases.

Use `--group-dir DIR` to save `many-groups.json` and the comparison images.
Without `--group-dir`, the comparison writes no files unless you request a
report with `--json PATH`.

The workload now batches all compatible anchored lines in one draw. Opaque
quads still use one draw per group. A comparison on a Radeon 780M with Mesa
26.0.8 used a 1280x720 pbuffer, no MSAA, 60 warmup frames, and 240 measured
frames:

| Groups | Draws before batching | Draws after batching | Upload per frame |
| ---: | ---: | ---: | ---: |
| 2 | 4 | **3** | 53,248 bytes |
| 64 | 128 | **65** | 53,248 bytes |

The 2-group and 64-group images matched at all 240 poses. The draw and upload
counts describe this workload. They do not predict viewer FPS.

Use the overlap fixture to check blend order separately:

```sh
cargo run --locked --release -p rocketsim_viewer \
  --features debug-bench --bin debug-render-bench -- \
  --check-anchored-overlap
```

The fixture compares coincident translucent lines spread over different group
counts. It also reverses the color order to make sure the image comparison can
see a blend-order error. Pass `--output PATH` to save an image.

The tool rejects `--groups-many` values above 256. It also enforces 65,536
total items, 4,096 items per group, and the 8 MiB scene estimate.

This workload is a renderer-only test. It uses one thread and one surfaceless
EGL context. It does not measure the viewer, the network transport, camera
culling, transparent or X-ray instances, car anchors, or GPU cache changes.
The fixed camera and ball paths are the verification poses. A Xephyr capture
with llvmpipe does not give native GPU timings.

## Capture a viewer screenshot

Use `input-review.py --drive` to capture a scene and stop the test processes
afterward. Build the viewer and drive example first:

```sh
cargo build -p rocketsim_viewer --bin rocketsim-viewer
cargo build -p rocketsim_vis --example drive
python3 tools/input-review.py --profile drive --drive \
  --output target/input-review/drive.png --wait 8
```

Open `target/input-review/drive.png` to inspect the result. The helper starts
Xephyr on `:99`, starts the viewer and drive example, then captures the
display. It stops its test processes when it exits.

The helper refuses to use an active X display. Pass `--display` with an unused
display if `:99` is busy. Pass `--port` with an unused port if another viewer
uses the default port, `39201`.

### Capture another X11 application

Use `vis-shot.sh` for a lower-level capture of an empty viewer or another X11
application. This example uses display `:100` to keep `:99` available for the
input-review helper:

```sh
tools/vis-shot.sh -d :100 -w 4 target/empty-viewer.png -- ./target/debug/rocketsim-viewer 39201
```

The script starts the command after `--` on Xephyr, waits, and captures the
display. It does not start a simulation. Use `-d DISPLAY`, `-g GEOMETRY`, and
`-w SECONDS` to change the display, image size, and capture delay.

Unlike `input-review.py`, this script can reuse an active display and leaves
Xephyr running. It stops only the command process it launched. It does not
stop that command's child processes or isolate its settings. Use the
input-review helper for isolated tests with a simulation.

## Build the input test probe

The probe runs a Soccar simulation, receives controls, and writes JSON Lines
records for controls, actions, mutators, and car state. Build it from its
standalone manifest, then generate the sample input profiles:

```sh
cargo build -p rocketsim_viewer --bin rocketsim-viewer
cargo build --manifest-path tools/Cargo.toml \
  --target-dir target/input-review/control-probe/target
python3 tools/input-review-profiles.py
```

The harness expects the probe at
`target/input-review/control-probe/target/debug/input-control-probe`.
Pass `--control-probe` to start it. Use `--mode thevoid` to test TheVoid instead
of Soccar. `--probe-seconds` limits the probe's lifetime to 1–120 seconds.
The harness can stop it sooner when capture finishes.

## Verify a keyboard binding

Run this test after you build the probe and generate the profiles:

```sh
python3 tools/input-review.py --profile keyboard \
  --settings target/input-review/profiles/keyboard.toml \
  --window 'rocketsim viewer' --control-probe --probe-seconds 30 \
  --action key:Escape --action key:1 \
  --action capture:target/input-review/keyboard-before.png \
  --action key:Up:down --action wait:1 \
  --action capture:target/input-review/keyboard-active.png \
  --action key:Up:up --action wait:1
python3 tools/verify-input-review.py \
  target/input-review/keyboard-controls.jsonl \
  --transition throttle --require 'throttle>=0.8' --state-moved
```

The profile binds the Up key to throttle. The helper selects the first car,
then holds and releases the key. The checker requires neutral and active
throttle values and a change in car position. Inspect the screenshots as well
as the checker result.

## Verify a controller axis

Prepare uinput access, then request a virtual controller with `--controller`:

```sh
python3 tools/input-review.py --profile pad-axis \
  --settings target/input-review/profiles/pad-axis.toml \
  --window 'rocketsim viewer' --controller --control-probe \
  --control-log target/input-review/pad-axis-controls.jsonl \
  --action key:Escape --action key:1 \
  --action axis:ABS_X:0 --action wait:0.5 \
  --action capture:target/input-review/pad-neutral.png \
  --action axis:ABS_X:28000 --action wait:0.5 \
  --action capture:target/input-review/pad-steer-right.png \
  --action axis:ABS_X:0 --action wait:0.5
python3 tools/verify-input-review.py \
  target/input-review/pad-axis-controls.jsonl \
  --transition steer --require 'steer>=0.8'
```

The profile binds the left stick X axis to steering. The checker requires a
change from neutral steering to active steering. The simulation log records
controls and car state, not camera position. Inspect screenshots to check
camera movement, menus, and binding capture.

## Settings, logs, and screenshots

`input-review.py` stores test artifacts under `target/input-review`. It gives
each profile a separate configuration directory. It does not use your normal
viewer settings. The viewer, scene, and Xephyr logs retain earlier runs. Each
probe run replaces its JSON Lines log. Use a different `--control-log` path
when you need to keep earlier records.

Use `--settings` to copy a TOML file into a profile's configuration directory.
To test saved bindings on a later run, use the same `--profile` without
`--settings`. This keeps the saved settings instead of replacing them.

Screenshots and control logs must stay under `target/input-review`. Use one
profile per input test. The generated profiles cover keyboard, mouse buttons,
mouse motion, wheel, controller buttons, axes, triggers, raw codes, and shared
bindings.

## Input actions

Pass actions with repeated `--action` options:

| Action | Result |
| --- | --- |
| `key:KEY` | Press and release an X11 key. |
| `key:KEY:down` / `key:KEY:up` | Hold or release a key. |
| `mouse:N:down` / `mouse:N:up` | Hold or release an X11 mouse button. |
| `click:X:Y[:button]` | Click at a screen position. |
| `move:X:Y` | Move the pointer. |
| `drag:X1:Y1:X2:Y2` | Drag with the primary button. |
| `wheel:UP` / `wheel:DOWN` | Send a scroll event. |
| `pad:BTN_SOUTH[:0|1]` | Release or press a virtual controller button. |
| `axis:ABS_X:VALUE` | Set a virtual controller axis value. |
| `focus:out` / `focus:in` | Remove or restore viewer focus. |
| `wait:SECONDS` | Wait for up to five seconds. |
| `capture:FILE` | Save a screenshot at this point. |

Controller actions require `--controller`. Key names use X11 keysyms, such as
`1` or `Escape`. Controller names use `evdev` codes. Use `--window` with a title
fragment to focus the viewer before sending input.

The checker supports `--neutral`, `--transition FIELD`, `--state-moved`, and
conditions such as `--require 'jump=true'`. Use screenshots for visual results;
the checker does not inspect images.

The helper can start the drive example instead of the probe with `--drive`.
Build the drive example first. Do not combine `--drive` and `--control-probe`.

## Compare simulation output with RocketGPU

Use the opt-in [exact-output harness](rocketgpu-parity/README.md) with a
local checkout at the pinned revision and a local collision mesh directory.
The harness compares every field bit for bit and reports the first difference.
It keeps generated files under `target/rocketgpu-parity/`.

## Troubleshooting

- **Xephyr does not start:** Check your desktop connection and the selected
  display. Input-review errors appear in `target/input-review/xephyr.log`.
  For `vis-shot.sh -d :100`, check `/tmp/xephyr-100.log`.
- **The port is in use:** Pass `--port` with an unused port. Do not stop another
  user's viewer to free the port.
- **The scene is empty:** Check the simulation's mesh setup and connection.
  Screenshot helpers do not provide collision meshes.
- **Input has no effect:** Use `--window` to focus the viewer. Close settings
  and select a car. Confirm that the profile contains the expected binding.
- **The virtual controller cannot start:** Install Python `evdev` and configure
  permission to create a uinput device. Do not disable host input devices.
- **A connection reports a version mismatch:** Rebuild the viewer and probe
  from the same checkout.

See `python3 tools/input-review.py --help` and
`python3 tools/verify-input-review.py --help` for all command options.
