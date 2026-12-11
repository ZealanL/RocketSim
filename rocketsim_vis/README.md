# rocketsim_vis

Use `rocketsim_vis` to connect your RocketSim simulation to the separate
`rocketsim-viewer` application. You can send simulation frames and debug
drawing. You can also receive driving controls and action requests.

This crate does not open a window or include a renderer. Your simulation
does not need the viewer's graphics dependencies. See the
[viewer guide](../rocketsim_viewer/README.md) if you only want to view or drive
an existing simulation.

## Try the workspace example

From a source checkout, [prepare the collision meshes](../README.md#prepare-the-collision-meshes),
then run:

```sh
cargo run -p rocketsim_vis --example minimal
```

This builds the matching viewer and shows a car driving for about five
seconds. To drive the car yourself, use the `drive` example instead:

```sh
cargo run --release --example drive
```

Select the first car with `1`. Close settings with `Escape` before driving.
Stop the drive example with Ctrl-C in its terminal.

## Add viewing to your application

Add matching simulation and connection crates to your `Cargo.toml`:

```toml
[dependencies]
rocketsim = "0.4"
rocketsim_vis = "0.4"
```

This guide uses the 0.4 API. Use matching versions of both crates.

Before you run your application:

1. [Prepare the collision meshes](../README.md#prepare-the-collision-meshes)
   for the simulation. `init_from_default` reads `./collision_meshes/` relative
   to the process's working directory.
2. [Install or build the viewer](../rocketsim_viewer/README.md#install-the-viewer-separately).
   Adding `rocketsim_vis` to an external application does not install it.
3. Make `rocketsim-viewer` available on `PATH`, or set `ROCKETSIM_VIEWER` to
   its executable path.

### Send your first frames

This complete program loads the meshes, starts or connects to the default
viewer, and drives a car for about two seconds:

```rust,no_run
use std::{thread, time::Duration};

use rocketsim::{
    Arena, CarBodyConfig, CarControls, GameMode, Team, init_from_default,
};
use rocketsim_vis::ArenaVisExt;

fn main() -> std::io::Result<()> {
    init_from_default(true)?;

    let mut arena = Arena::new(GameMode::Soccar);
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.reset_to_random_kickoff(None);
    arena.try_set_vis_enabled(true)?;
    arena.set_car_controls(car, CarControls::default().with_throttle(1.0));

    for _ in 0..240 {
        arena.step_tick();
        thread::sleep(Duration::from_micros(8_333));
    }

    arena.try_set_vis_enabled(false)?;
    Ok(())
}
```

Each `step_tick` advances the simulation by `1/120` second. The sleep makes
this small example run near real time. For interactive applications, use
[`TickPacer`](https://docs.rs/rocketsim_vis/latest/rocketsim_vis/pace/struct.TickPacer.html)
to pace the simulation and limit catch-up work. For batch simulation, omit
wall-clock sleeps and run the required number of ticks.

`try_set_vis_enabled(true)` uses `127.0.0.1:39201`. It starts a viewer if none
is listening there. A viewer started by the crate closes when its last
attachment or viewer handle is released. A viewer you start yourself stays
open after the simulation disconnects.

Use the `try_set_*` methods when your application needs to handle errors.
The methods without `try_` report errors to standard error instead.

## Connect to a viewer you start yourself

Start an installed viewer on a separate port:

```sh
rocketsim-viewer 39202
```

In the program above, replace `arena.try_set_vis_enabled(true)?` with:

```rust
arena.try_set_net_vis(Some("127.0.0.1:39202"))?;
```

`try_set_net_vis` never starts a viewer. Pass `None` to disconnect:

```rust
arena.try_set_net_vis(None)?;
```

Each viewer accepts one arena. Use a separate viewer process and port for each
arena. A second arena in the same process gets `AddrInUse` if it tries to use
an address already attached to another arena.

Addresses must be numeric IP-and-port addresses. Host names are not resolved.
The viewer binds to loopback by default. The protocol has no authentication.
Use non-loopback addresses only on trusted networks, and restrict access with
a firewall.

## Apply viewer controls

Sending frames does not let the viewer change your simulation. Your
application decides whether to apply controls, actions, and mutators.

To let the viewer drive the single car in the program above, remove the fixed
throttle assignment. Put this code before `arena.step_tick()` in the loop:

```rust
let controls = arena.latest_vis_controls()
    .map_or_else(CarControls::default, |message| message.controls);
arena.set_car_controls(car, controls);
```

`latest_vis_controls` returns `None` when input is absent, disconnected, or
more than 250 ms old. The example sends neutral controls in that case.
For several cars, use the message's `car_index` to select the target. Release
the previous car's controls when the target changes.

The same message reports `spectated_car`: the index of the car the viewer is
watching, or `None` in a free camera or wide overview. It is independent of
`car_index` and is sent even in spectate-only mode, so a simulation can show
or log the watched car. Use `arena.latest_vis_spectated_car()` as a shortcut.
For example:

```rust
if let Some(car) = arena.latest_vis_spectated_car() {
    // The viewer is currently spectating `car`.
}
```

`take_vis_actions` consumes pending requests: bit 0 requests a reset, bit 1
a dribble, and bit 2 a ball launch. Your application must implement those
requests. See [`examples/drive.rs`](examples/drive.rs) for a complete loop that
handles controls, actions, mutators, and timing.

## Set viewer options

A simulation can send two viewer options: spectate-only mode and a camera
request. The viewer applies them. This crate only transports them.

Use `set_vis_spectate_only` to set the driving lock:

```rust
use rocketsim_vis::ArenaVisExt;

arena.set_vis_spectate_only(true)?;
```

With `true`, the viewer locks local driving. With `false`, the viewer uses its
own driving setting again. The lock does not block camera input, action
requests, custom action presses, or mutator values. To make the simulation
read-only, do not apply viewer requests to it.

Use `set_vis_camera` to request a camera:

```rust
use rocketsim_vis::{ArenaVisExt, proto::ViewerCamera};

arena.set_vis_camera(ViewerCamera::Follow(blue as u32))?;
```

Each call creates a new camera request, even if the mode is unchanged. If
requests arrive faster than the viewer can apply them, the latest wins.
Local camera controls remain available after the request. A reconnect
receives the latest camera request again. The viewer does not save the
simulation's camera selection or driving lock to its settings file.

Use `ViewerCamera::Birds`, `Follow`, `Auto`, `Director`, or `Free` to select
one of the five views. To read which car the viewer is watching, use
`latest_vis_spectated_car`.

`Follow` and `Auto` take a zero-based arena roster index. This is the same
index as `spectated_car` in a control message. Removing a car can change later
indices. If the requested index is not present, the viewer waits for it or for
another camera request.

Both methods return `NotConnected` when no viewer is attached. A slow or
absent viewer does not block the simulation. The sender keeps the latest
combined value across skipped physics frames and sends it before the first
physics frame when it is already set.

## Read sender diagnostics

Use `arena.vis_diagnostics()` to read frame counters and the last sender error.
It returns `None` when no viewer is attached:

```rust
use rocketsim_vis::ArenaVisExt;

if let Some(diagnostics) = arena.vis_diagnostics() {
    if let Some(error) = &diagnostics.last_error {
        eprintln!("viewer sender error ({:?}): {error}", error.kind);
    }
    println!(
        "published {} sent {} coalesced {} dropped {}",
        diagnostics.frames_published,
        diagnostics.frames_sent,
        diagnostics.frames_coalesced,
        diagnostics.frames_dropped,
    );
}
```

Frames are latest-only. A slow viewer misses intermediate frames by design.
The counters have these meanings:

- `frames_published` counts each simulation update that publishes a frame.
- `frames_coalesced` counts a frame that the sender replaced with a newer
  frame before it took the older frame for sending. The newer state is kept.
  This is normal sampling.
- `frames_dropped` counts a frame that never became a frame message. The
  simulation does not wait for the sender. A frame is dropped when the sender
  holds the pending frame during the update, or when an encode error cancels
  the frame.
- `frames_sent` counts frame messages fully written to a connected viewer. A
  reconnect can send the newest frame again.

If the connection ends while a frame is only partly written, it is not counted
as dropped. The next connection sends the newest available frame. A partly
written frame can be superseded by a newer frame at that point. It then appears
in no counter.

`last_error` holds the most recent connection or encode error that stopped
the sender. It stays until a newer error replaces it or you call
`arena.clear_vis_last_error()`. It is a history value, not current health. Use
`vis_connected()` for the current connection. A clean close by the viewer is
not an error. A debug delta that fails to encode, but falls back to a full
scene, is a warning only.

## Custom actions

Declare named actions with default keyboard keys. The viewer shows them in
**Bindings → Custom**, where each action has two slots. Users can rebind those
slots to a keyboard key, mouse button or motion, or controller button or axis.
Bindings are saved in the viewer's `settings.toml` under `custom_action_bindings`
and keyed by action name, so they survive restarts and reconnects.

An action can also declare an on-screen button. The viewer draws these in its
**Actions** window. A button press uses the same event as a keybind press. A
button-only action needs no keybind: an empty button label uses the action name.

```rust
use rocketsim_vis::{ArenaVisExt, proto::CustomActionDef};

arena.set_vis_custom_actions(vec![
    CustomActionDef {
        name: "show_route".into(),
        default_keys: vec!["F5".into(), "Space".into()],
        button: None,
    },
    CustomActionDef {
        name: "ping".into(),
        default_keys: vec!["V".into()],
        button: Some(rocketsim_vis::proto::CustomActionButtonDef {
            label: "Send ping".into(),
        }),
    },
    CustomActionDef::new("toggle_slow_mo").with_button(""),
])?;
```

Names must be unique, non-empty, and at most 64 bytes. Supply at most two key
names. The viewer parses key names with its own key table; an unknown name
leaves that slot unassigned. Button labels must be at most 64 bytes; an empty
label falls back to the action name.

Read presses in your simulation loop:

```rust
for name in arena.take_vis_custom_actions() {
    match name.as_str() {
        "show_route" => { /* toggle a route overlay */ }
        "ping" => { /* respond to a ping */ }
        _ => {}
    }
}
```

Presses are edge events and accumulate until read. Keybind presses and
on-screen button presses arrive in the same list, so the simulation does not
need to know which control fired. The viewer reports them on every control
message, including in spectate-only mode. Declare actions after
you attach a viewer. A network reconnect re-sends the current declaration; a
detach and reattach creates a fresh connection, so declare again after
reattaching. At most 64 custom actions are supported.

## Car name tags

Assign optional name tags to cars with `arena.set_vis_car_names(...)`. Use the
car index returned by `arena.add_car`:

```rust
let blue = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
let orange = arena.add_car(Team::Orange, CarBodyConfig::OCTANE);
arena.set_vis_car_names(vec![
    (blue, "Alice".into()),
    (orange, "Bob".into()),
])?;
```

The viewer draws each tag above its car in world space. The tag keeps a
constant screen gap above the car as the camera moves closer or farther away.
No tag is drawn for the car the viewer is spectating. The viewer's
**Display → Overlays → Car name tags** checkbox turns tags off if needed.

Names arrive on connect and whenever you call `set_vis_car_names` again, so
they survive reconnects. Pass an empty list to remove all tags. Names are
limited to 64 bytes and car indices must be unique.

Run `cargo run -p rocketsim_vis --example name_tags` for a small two-car demo.
It connects to `127.0.0.1:39201` by default; pass `--addr IP:PORT` to use
another viewer.

## Retained debug rendering

After attaching a viewer, get a cloneable renderer with
`arena.debug_renderer()`. It returns `None` when the arena is not attached.
`arena.try_set_net_vis(Some(address))?` connects to an existing viewer and
returns address or connection setup errors. This method does not launch a
viewer.

This example replaces a named group, then changes only its transform. It
assumes `arena` is mutable and the connection is attached:

```rust
use rocketsim_vis::debug::{
    Color, DebugRenderer, DepthMode, DrawList, GroupOptions, GroupTransform,
    Lifetime, Width,
};

let renderer: DebugRenderer = arena.debug_renderer().ok_or("not attached")?;
let mut drawing = DrawList::new();
drawing.line(
    [0.0, 0.0, 0.0],
    [100.0, 0.0, 0.0],
    Color::RED,
    Width::pixels(2.0),
    DepthMode::Test,
);
renderer.replace_group(
    "target",
    drawing,
    GroupOptions::new().lifetime(Lifetime::Persistent),
)?;

renderer.set_group_transform(
    "target",
    GroupTransform::from_position([0.0, 100.0, 0.0]),
)?;
```

`DrawList` supports explicit lines, polylines, points, meshes, mesh instances,
labels, rectangles, and helpers for boxes, circles, spheres, arrows, grids, and
axes. See [the retained rendering guide](DEBUG_RENDERING.md) for group updates,
anchors, resources, limits, and current rendering limits.

Use `DebugRenderer::draw_frame` for temporary marks. Use named groups for
persistent drawings. Both APIs use the same retained debug scene.

## Troubleshooting

- **Mesh loading fails:** Check the process's working directory. Use
  `rocketsim::init` with an explicit mesh directory if necessary. Handle
  initialization errors before you create an arena.
- **The viewer executable is not found:** Install it, build it, or set
  `ROCKETSIM_VIEWER` to its executable path. A workspace build alone does not
  add the binary to `PATH`. The launcher also checks local build locations
  beside the current executable before it searches `PATH`.
- **No scene appears:** Check the viewer address and confirm that your
  application calls `step_tick`. A connection alone does not send new frames.
- **Viewer input has no effect:** Apply the received controls in your loop.
  In the viewer, select a car, close settings, and disable spectate-only mode.
- **A second arena gets `AddrInUse`:** Use another viewer process and port.

## Compatibility

See the [0.2-to-0.3 migration guide](https://github.com/ZealanL/RocketSim/blob/v0.3.0/MIGRATING.md)
for changes to published APIs.

Keep `rocketsim`, `rocketsim_vis`, and `rocketsim_viewer` on matching versions.
Version 0.3 uses protocol version 1. Use matching builds of `rocketsim_vis`
and `rocketsim_viewer`. The installed viewer does not need collision meshes
because the simulation sends scene geometry.

The old `backend`, `camera`, and `VisInst` interfaces are no longer available.
Use `ArenaVisExt` for simulation connections and `debug::DebugRenderer` for
drawing. `proto::DebugDraw` and `VisFrame.debug` are removed. Do not use the
standalone frame codecs or control ports.

Custom viewer code uses `transport::viewer::ViewerListener::{bind, try_bind}`
and reads a unified `ViewerSnapshot`. Its fields include the generation,
connection status, optional `Arc<VisFrame>`, scene metadata, retained debug
scene, and counters. This replaces the old `FrameClient` API. `ArenaVisExt` and
`NetVis` remain the simulation-facing connection APIs. Viewer camera code
belongs to `rocketsim_viewer`.

The Rust API and the wire format changed during development. The protocol
version remains `1` because this format is not released. Rebuild the
simulation and viewer together. Earlier development binaries are not
compatible.

`SimMsg` has a `ViewerOptions` message. It carries spectate-only mode, an
optional camera, and a camera revision. This message was appended without an
enumerator or protocol version change. A simulation that sends it still needs
a matching viewer build.

See the [API guide](https://docs.rs/rocketsim_vis) for complete examples of
connections, controls, and timing. The
[debug-rendering API](https://docs.rs/rocketsim_vis/latest/rocketsim_vis/debug/)
includes tested examples for frame drawings, persistent groups, reusable
meshes and textures, lifetimes, and handle errors.

## License

The source uses the [MIT license](LICENSE). This crate does not include the
viewer's bundled assets. Your own debug meshes and textures keep their
original license terms.
