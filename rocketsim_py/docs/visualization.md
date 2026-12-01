# RocketSim visualization from Python

The `rocketsim.vis` package connects a simulation arena to a detached viewer.
It also receives frames and viewer input without a display. Use it for
interactive inspection, recorded analysis, and loopback tests.

The simulation owns the result. The viewer supplies frames and optional input.
Your loop decides which controls, actions, and mutators to apply.

---

## Import the public API

```python
import rocketsim
from rocketsim import vis
```

`rocketsim.vis` re-exports the public debug drawing API. Use it as
`vis.DebugRenderer`, `vis.Color`, and so on. The lower-level protocol module is
`vis.protocol`.

`Arena(GameMode.THE_VOID)` works without collision meshes. Call
`rocketsim.init(...)` before you create an arena for another game mode.

## Connect to an existing viewer or launch one

Use `vis.connect` when the viewer is already running. Use `vis.launch` when
the program must start or reuse a viewer.

| Function | Starts a viewer | Default address |
| --- | --- | --- |
| `vis.connect(arena, address=vis.DEFAULT_VIEWER_ADDR)` | No | `127.0.0.1:39201` |
| `vis.launch(arena, address=vis.DEFAULT_VIEWER_ADDR, executable=None)` | Yes | `127.0.0.1:39201` |

Both functions return a `ViewerSession`.

```python
import rocketsim
from rocketsim import vis

arena = rocketsim.Arena(rocketsim.GameMode.THE_VOID)
with vis.connect(arena, "127.0.0.1:39201") as session:
    for _ in range(240):
        arena.advance(1)
```

`connect` does not start a process. The sender retries until a viewer accepts
the connection. `launch` starts a viewer when it finds no listener. The
launcher checks `ROCKETSIM_VIEWER`, local build locations near the application,
then executable directories on `PATH`. Pass `executable` to use one viewer
file.

Use a numeric `IP:port` address. Host names are not resolved. One arena accepts
one session. An arena with a Rust viewer attachment is rejected.

`DEFAULT_VIEWER_ADDR` is `127.0.0.1:39201`. `DEFAULT_PORT` is `39201`.

## Release a session and its leases

Use a context manager or call `close()`. Close is idempotent.

```python
session = vis.connect(arena, "127.0.0.1:39201")
try:
    arena.advance(1)
finally:
    session.close()
```

Close stops the sender thread and releases the address lease. A viewer process
that the launcher started closes when the last lease is released. A viewer that
you started stays open.

Close does not borrow the arena. You can close a session while another thread
steps the arena. A stopped session skips later snapshots. An old closed session
does not detach a newer session for the same arena.

`ViewerSession.address` returns the numeric address. `ViewerSession.connected`
returns the current connection state.

## Pace the simulation

The simulation advances by `1 / 120` second per tick. `arena.advance(count)`
runs ticks without building Python events. `arena.step(count)` returns events.

Use `vis.TickPacer` for interactive pacing. `wait()` sleeps until the next
deadline and returns the number of ticks to run. Run one `advance(1)` or
`step(1)` for each returned tick.

```python
from rocketsim import vis

pacer = vis.TickPacer.at_120hz()
for _ in range(120):
    for _ in range(pacer.wait()):
        arena.advance(1)
print(pacer.stats().ticks, pacer.stats().dropped)
```

`TickPacer(interval, max_catch_up)` accepts an interval in seconds. The default
is `1 / 120` second and five catch-up ticks. `pacer.interval` returns the
interval in seconds. `pacer.stats()` returns `PaceStats` with `ticks`,
`dropped`, and `max_backlog`.

For batch work, call `advance(count)` without a pacer. A viewer connection does
not make the simulation wait for the network.

## Read viewer controls

Call `latest_controls()` before a tick. It returns a `ControlMsg` or `None`.

`None` means one of these conditions:

- the viewer sent no controls
- the connection is down
- the newest controls are more than 250 ms old

Apply neutral controls when you get `None`. This is the stale neutral policy.

```python
controls = session.latest_controls()
if controls is None or controls.car_index >= arena.num_cars():
    arena.set_car_controls(0, rocketsim.CarControls())
else:
    arena.set_car_controls(controls.car_index, controls.controls)
```

The stock viewer sends `car_index == 2**32 - 1` in spectate-only mode. Check
the index before you use it. Keep the car's existing policy when the index is
invalid.

`ControlMsg` contains these fields:

| Field | Meaning |
| --- | --- |
| `car_index` | Car that the viewer drives |
| `controls` | Typed `rocketsim.CarControls` |
| `buttons` | One-time action bits |
| `mutators` | Mutator flag bits |
| `seq` | Viewer sequence number |
| `generation` | Connection generation |
| `spectated_car` | Car that the viewer watches, or `None` |
| `custom_presses` | Custom action press bits |

`session.spectated_car()` returns the watched car. It returns `None` for a free
camera. It is independent of the driven car.

The simulation does not apply controls. The example applies a control only
after it checks the car index.

## Read actions and mutators

`take_actions()` returns and clears action bits. Apply each action yourself.

```python
actions = session.take_actions()
if actions & vis.ACTION_RESET:
    arena.reset_to_random_kickoff(0)
if actions & vis.ACTION_DRIBBLE:
    pass
if actions & vis.ACTION_BALL_LAUNCH:
    pass
```

The action constants are `ACTION_RESET`, `ACTION_DRIBBLE`, and
`ACTION_BALL_LAUNCH`.

Mutator flags arrive in `ControlMsg.mutators`. Use `vis.MUT_*` to test them.
`vis.Mutators` applies four per-car options before a tick:

```python
mutators = vis.Mutators(unlimited_boost=True)
mutators.apply_pre_tick(arena, 0)
arena.advance(1)
```

`Mutators` also supports `boost_recharge`, `recharge_per_second`,
`unlimited_flips`, and `unlimited_double_jumps`. It does not change the arena
until you call `apply_pre_tick`.

## Declare custom actions

Declare an ordered list with `set_custom_actions`. Each action has a name, up to
two default keyboard keys, and an optional button.

```python
from rocketsim import vis

session.set_custom_actions(
    [
        vis.CustomActionDef("show_route", ("F5", "Space")),
        vis.CustomActionDef(
            "ping",
            ("V",),
            vis.CustomActionButtonDef("Send ping"),
        ),
        vis.CustomActionDef(
            "toggle_slow_mo",
            button=vis.CustomActionButtonDef(""),
        ),
    ]
)
```

Read presses with `take_custom_actions()`. The result is a list of names in
declaration order. An empty list means no action was pressed.

```python
for name in session.take_custom_actions():
    print("pressed", name)
```

`take_custom_press_mask()` returns the press bits instead. It consumes the same
pending presses. Use one of these two methods, not both.

Limits:

- `MAX_CUSTOM_ACTIONS` is `64`.
- `MAX_CUSTOM_ACTION_NAME_BYTES` is `64`.
- `MAX_CUSTOM_ACTION_KEY_BYTES` is `32`.
- `MAX_CUSTOM_ACTION_DEFAULT_KEYS` is `2`.
- `MAX_CUSTOM_BUTTON_LABEL_BYTES` is `64`.

Names must be unique and non-empty. Declare actions after you attach a viewer.
The sender republishes the declaration on a reconnect.

## Name cars

Assign optional name tags by car index.

```python
session.set_car_names({0: "Alice", 1: "Bob"})
```

Pass an empty list or mapping to remove all tags. Names survive reconnects.
`ViewerListener` snapshots expose the received declaration:

```python
decl = listener.snapshot().car_names
print(decl.names)
```

Limits are `MAX_CAR_NAMES` (`256`) and `MAX_CAR_NAME_BYTES` (`64`). Car indices
must be unique in one declaration.

## Check the connection and sender diagnostics

`session.connected` is the current socket state. It changes when the sender
connects or disconnects.

`session.diagnostics()` returns `SenderDiagnostics`, or `None` after close. The
diagnostics are counters and history, not a health signal.

```python
diagnostics = session.diagnostics()
if diagnostics is not None:
    print(
        diagnostics.frames_published,
        diagnostics.frames_sent,
        diagnostics.frames_coalesced,
        diagnostics.frames_dropped,
    )
    if diagnostics.last_error is not None:
        print(diagnostics.last_error.kind, diagnostics.last_error.message)
```

The counters mean:

- `frames_published` counts simulation updates that published a frame.
- `frames_sent` counts complete frames written to a viewer.
- `frames_coalesced` counts a pending frame replaced by a newer frame.
- `frames_dropped` counts a published frame that never became a message.
- `connect_failures` counts failed connection attempts.
- `last_error` holds the newest connection or encode error.

A clean viewer close is not an error. `last_error` stays until a newer error
replaces it or you call `session.clear_last_error()`.

## Receive frames without a viewer

`vis.ViewerListener` is the viewer-side API. It binds one numeric address and
accepts one simulation connection. A listener works without a viewer process or
a display.

```python
from rocketsim import vis

with vis.ViewerListener("127.0.0.1:0") as listener:
    print(listener.local_addr)
    with vis.connect(arena, listener.local_addr) as session:
        for _ in range(120):
            arena.advance(1)
        snapshot = listener.snapshot()
        if snapshot.frame is not None:
            print(snapshot.frame.state.tick_count)
```

Pass port `0` to select an available port. Read the selected address with
`listener.local_addr`.

A `Snapshot` contains one consistent state:

| Property | Meaning |
| --- | --- |
| `generation` | Connection generation |
| `status` | `"waiting"` or `"connected"` |
| `connected` | True when the status is connected |
| `peer` | Simulation address, or `None` |
| `received` | Frames decoded since the listener started |
| `debug_transfers` | Retained-scene transfers applied |
| `frame` | Latest `Frame`, or `None` |
| `scene` | Canonical `Scene`, or `None` |
| `debug` | Filtered `DebugScene` |
| `custom_actions` | Received custom action declaration |
| `car_names` | Received car name declaration |

`Snapshot` values do not change after creation. The frame, scene, and debug
scene come from one session lock. They share native storage. Polling a snapshot
does not copy the full frame or scene.

`Frame` exposes `dt`, `debug_tick`, `state`, `scene`, and `to_dict()`.
`Frame.state` converts the typed `ArenaState` only when you read it.

`Scene` exposes `game_mode`, `ball_radius`, `meshes`, `validate()`, and
`to_dict()`. `ball_radius` uses Unreal units. `meshes` contains collision
records with vertices in Unreal units. `Frame.scene` is often `None`. Use
`snapshot.scene` for the session metadata.

`ViewerListener.send_controls(message, generation=None)` queues controls.
`queue_custom_press(index, generation=None)` queues one custom action press.
The generation check and custom press merge are atomic. Pass
`snapshot.generation` to reject messages from an older connection. Both methods
return `True` when the listener accepts the message. This is not a delivery
confirmation.

## Draw retained debug geometry

Get a renderer after you attach a viewer:

```python
renderer = session.debug_renderer()
```

`debug_renderer()` returns a `DebugRenderer`, or `None` after close. A detached
`vis.DebugRenderer()` works without a viewer.

Draw into a named group with a context manager. The group changes only when the
`with` body completes without an error.

```python
from rocketsim import vis

renderer = vis.DebugRenderer()
with renderer.draw_group("marker") as draw:
    draw.line(
        (0, 0, 0),
        (100, 0, 0),
        color=vis.Color.RED,
        width=vis.Width.pixels(2),
        depth=vis.DepthMode.TEST,
    )
    draw.point(
        (0, 0, 0),
        color=vis.Color.GREEN,
        size=vis.Width.world(20),
    )

scene = renderer.snapshot()
assert "marker" in scene.group_names()
assert not scene.is_empty
```

Use `draw_frame()` for a drawing that lasts through one simulation update:

```python
renderer = session.debug_renderer()
if renderer is not None:
    with renderer.draw_frame() as draw:
        draw.text_2d((0.02, 0.03), "one frame")
```

Use `replace_group` when you keep a `Draw` list. Use `set_group_visible`,
`set_group_transform`, and `set_group_anchor` to change a group without
replacing its geometry or restarting its lifetime.

`renderer.snapshot()` returns an immutable `DebugScene`. It exposes
`revision`, `group_count()`, `group_names()`, `groups`, `meshes`, `textures`,
`total_items()`, and `estimated_bytes()`. Read one group with
`scene["name"]` or `scene.get_group("name")`.

### Lifetimes

| Lifetime | Use |
| --- | --- |
| `vis.Lifetime.persistent()` | Keep until replacement or clear |
| `vis.Lifetime.frame()` | Keep through the next simulation update |
| `vis.Lifetime.ticks(count)` | Expire after simulation updates |
| `vis.Lifetime.seconds(seconds)` | Expire after wall-clock time |

`Lifetime.frame()` follows simulation updates, not wall-clock time. It is not
the 250 ms control timeout. Tick lifetimes accept `1` to `1_000_000` updates.
Seconds lifetimes accept finite values from `0.001` to `3600` seconds. Tick
lifetimes use the simulation update clock. Seconds lifetimes use wall-clock
time. A disconnected or paused simulation can keep retained groups. A transform
update does not restart a lifetime.

A detached renderer advances tick lifetimes with `renderer.advance_tick()`.
`renderer.prune_expired()` removes expired groups now.

### Limits

| Constant | Value |
| --- | --- |
| `vis.MAX_GROUPS` | `256` |
| `vis.MAX_ITEMS_PER_GROUP` | `4096` |
| `vis.MAX_TOTAL_ITEMS` | `65536` |
| `vis.MAX_POLYLINE_POINTS` | `4096` |
| `vis.MAX_MESH_VERTICES` | `65536` |
| `vis.MAX_MESH_INDICES` | `262144` |
| `vis.MAX_MESHES` | `128` |
| `vis.MAX_TEXTURES` | `64` |
| `vis.MAX_TEXTURE_DIM` | `1024` |
| `vis.MAX_TEXTURE_BYTES` | `4 MiB` |
| `vis.MAX_TEXT_LEN` | `1024` bytes |
| `vis.MAX_NAME_LEN` | `64` bytes |
| `vis.MAX_DEBUG_BYTES` | `8 MiB` |

Names use 1 to 64 UTF-8 bytes. Each slash-separated segment must be non-empty.
A segment cannot be `.` or `..`. Names cannot contain whitespace or control
characters.

Invalid names, colors, widths, anchors, transforms, lifetimes, missing
resources, stale item handles, and scene limits raise a subclass of
`vis.DebugError`. These include `vis.DebugValidationError`,
`vis.DebugInvalidNameError`, `vis.DebugNotFoundError`,
`vis.DebugResourceInUseError`, `vis.DebugStaleHandleError`, and
`vis.DebugPayloadTooLargeError`.

### Units and coordinate spaces

World positions use Unreal units. There are 50 Unreal units per meter. `+Z`
points up. Group items use group-local coordinates.

`vis.Width.world(value)` uses Unreal units. `vis.Width.pixels(value)` uses
screen pixels. A plain number for `width` follows the method default, usually
pixels.

Screen positions use viewport fractions. Use them with `text_2d` and `rect`.
World labels use `text_3d`. World labels render as overlays and do not use
depth testing.

`vis.DepthMode.TEST` lets opaque world geometry hide a drawing.
`vis.DepthMode.ALWAYS` draws over the world. `vis.DepthMode.XRAY` shows hidden
geometry with reduced opacity. Draw world overlays after world effects.

`vis.GroupTransform` applies scale, then rotation, then translation. Its
rotation is a row-major matrix. Use `vis.Anchor.world()`, `vis.Anchor.ball(...)`,
or `vis.Anchor.car(car_id, ...)` to follow a live object. An anchored line can
use a different anchor at each endpoint.

Reusable meshes and textures use `renderer.mesh(id).insert(...)` and
`renderer.texture(id).insert(...)`. Insert a resource before a group refers to
it. A resource cannot be removed while a group uses it. Use
`vis.BuiltinMesh` and `vis.BuiltinTexture` for viewer-provided assets.

The current renderer does not support dashed lines, separate 2D line items, or
oriented world text. Picking is not implemented. Transparency sorting is per
instance. Intersecting translucent triangles can need another method.

## Use the low-level protocol

Normal programs should use `ViewerSession` and `ViewerListener`. Advanced tools
can use the codecs in `vis.protocol`.

```python
from rocketsim import vis

message = vis.ControlMsg(
    car_index=0,
    controls=rocketsim.CarControls(throttle=1.0),
)
wire = vis.protocol.encode_control(message)
decoded = vis.protocol.decode_control(wire)
if decoded is not None:
    control, consumed = decoded
    print(control.car_index, consumed)
```

The protocol module provides:

- `encode_control` and `decode_control`
- `encode_sim` and `decode_sim`
- `encode_debug_sync` and `decode_debug_sync`
- `split_debug_sync`

`decode_control` and `decode_sim` return `None` when the input is incomplete.
Malformed input raises `vis.protocol.ProtocolError`. Encoding uses the existing
protocol validation rules. The wire format does not change.

Simulation messages use serde-shaped records. A `SimMsg` frame message is
`{"Frame": ...}`. `Frame.to_dict()` returns the inner frame record.
`Scene.to_dict()` returns the scene record.

Protocol limits:

| Constant | Value |
| --- | --- |
| `vis.protocol.PROTOCOL_VERSION` | `1` |
| `vis.MAX_CONTROL_BYTES` | `1024` |
| `vis.MAX_SCENE_BYTES` | `24 MiB` |
| `vis.MAX_SIM_MSG_BYTES` | `32 MiB` |
| `vis.MAX_DEBUG_SYNC_BYTES` | `8 MiB` |
| `vis.DEBUG_CHUNK_SIZE` | `16 KiB` |
| `vis.MAX_CHUNKS_PER_TRANSFER` | `512` |

Physics frames are latest-only. A slow viewer can miss intermediate frames.
Retained scene updates use reliable full and delta transfers. A reconnect
starts a clean session. Use the snapshot generation to reject stale controls
and custom action presses.

## Network trust

The viewer protocol has no authentication and no encryption. The default
address is loopback.

Use remote addresses only on a trusted network. Restrict access with a firewall.
Use one viewer process and port for each arena. A listener accepts one
simulation at a time.

## Run the loopback example

`rocketsim_py/examples/viewer_loopback.py` runs a simulation and a
`ViewerListener` in one process. It uses port `0`, a bounded timeout, and
`GameMode.THE_VOID`. It needs no viewer process, collision meshes, or display.

```sh
python rocketsim_py/examples/viewer_loopback.py
```

The example sends one control message and one reset action. It prints the
received controls, action bits, and state. It fails when the values do not
arrive.

The example follows the stale neutral policy. It applies neutral controls
until a fresh control message arrives. It applies viewer controls only after it
checks the car index.

## Troubleshooting

- **No frames appear:** call `arena.advance()` or `arena.step()`. A connection
  alone does not send new frames.
- **Controls have no effect:** the application must apply them. Check
  `car_index` and apply neutral controls when `latest_controls()` is `None`.
- **The viewer is not found:** install `rocketsim-viewer`, put it on `PATH`, or
  pass `executable` to `vis.launch`.
- **The address is in use:** use a separate viewer port for each arena.
- **Debug drawing does not appear:** check depth mode, group visibility, and
  lifetime. Check that the viewer has debug rendering enabled.
