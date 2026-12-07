# Migrate RocketSim

- [From 0.3 to 0.4](#from-03-to-04)
- [From 0.2 to 0.3](#from-02-to-03)

If you are upgrading from 0.2 to 0.4, start with the 0.2-to-0.3 section.
Then apply the 0.3-to-0.4 changes.

---

## From 0.3 to 0.4

Use a different method for car placement, replay seeding, and exact
continuation. Build car bodies with presets or `CarBodyConfig::custom`.

### Remove the `native-math` feature

Engine-style scalar math is now unconditional. Remove `native-math` from every
Cargo feature list. Cargo rejects an unknown feature name.

### Remove the `box-triangle-gjk` feature

GJK/EPA now handles arena triangle contacts and car-to-car demolition impact
poses in every build. Remove `box-triangle-gjk` from Cargo feature lists and
build commands. The custom SAT path is no longer available. If your build used
SAT, contact points and demolition outcomes can differ.

### Choose the car state operation

| 0.3 | 0.4 | Use it to |
| --- | --- | --- |
| `set_car_state(index, core)` | `place_car(index, core)` | Place or reset a car. Derive tuning and clear transient car contacts. |
| `set_car_state_full(index, state)` | `seed_car_state(index, state)` | Seed the fields and cache supplied in a `CarState`. |
| `edit_car_state_full(index, edit)` | `edit_car_state(index, edit)` | Change selected fields and synchronize the physics body. |

`set_car_state(index, core)` still works but is deprecated. The other two old
names are removed. The new names do not change how the methods write state.

All three operations synchronize the physics body and clear its accumulated
velocities and cached car impulses. Seeding and editing keep internal wheel
contacts and the sticky gate. None of the three clears retained collision
manifolds. Call `clear_persistent_manifolds` after a far teleport. Use
`refresh_car_contacts` if you need fresh contact state before the next tick.

Position and linear velocity pass through the physics units on import. Values
that cannot round-trip exactly can change when you read them back. This
applies even if an `edit_car_state` call leaves those fields untouched.

Use `get_arena_state` for a public snapshot. To branch a simulation, call
`arena.clone()`. The clone copies the physics world, retained contacts,
events, and random generator state. It keeps static meshes shared. Reattach
the visualizer if needed. A clone is not a file format.

### Replace car body field reads and writes

Read fields with getter methods, such as `config.hitbox_size()`. Use builders
to change a value. Use `CarBodyConfig::custom` instead of a struct literal.
`WheelPairConfig` still supports struct literals.

```rust
use rocketsim::{CarBodyConfig, CarBodyPreset};

let stock = CarBodyConfig::DOMINUS;
let tuned = stock.with_dodge_deadzone(0.35);
assert_eq!(tuned.preset(), Some(CarBodyPreset::Dominus));

let custom = CarBodyConfig::custom(
    stock.hitbox_size(),
    stock.hitbox_pos_offset(),
    stock.front_wheels(),
    stock.back_wheels(),
)
.with_respawn_height_uu(40.0);
assert_eq!(custom.preset(), None);
```

A preset identifies which body you selected. It does not guarantee stock
geometry. A preset is not an arena index, physics `BodyId`, or viewer asset ID.
The demo respawn height override does not change first placement or kickoff.
A stock car uses its body-specific height after a demolition. A timed demo
respawn clears the old body's control and wheel history. It applies the
queued controls on the first active tick, before the car has wheel contact.

Old JSON with no `preset` field uses the preset that uniquely matches its
geometry, if there is one. Use `"preset": null` to mark a body as custom.
Protocol 1 keeps its original binary layout. It does not carry explicit preset
identity or the custom demo respawn height. The viewer infers the preset from
geometry on protocol 1 connections. Do not use an arena snapshot as a portable
physics copy.

The Dominus, Breakout, and Hybrid presets use body-specific steering and
powerslide curves. The Psyclops preset uses its own powerslide curve.
Serialized configurations keep their stored curves. To use the new defaults,
start with the preset constant and apply your tuning overrides again.

### Lock ball rotation without forcing identity

Use `ArenaConfig::with_ball_rotation(BallRotationMode::Locked)` to skip
integration of the sphere ball's orientation. The arena still quantizes the
orientation at tick start and uses angular velocity for contacts.
`with_no_ball_rot(true)` still forces identity and takes precedence. Neither
option applies to the Snowday puck.

### Read bot observations only when needed

The default `rlbot` feature exposes `rocketsim::rlbot::v5`. It adds no
dependencies or physics step work. Set `default-features = false` on every
dependency that would enable the feature to omit it.

Own a `CarObserver` for each arena car. After every tick, call
`observer.update(arena.get_car_state(car), arena.mutator_config())`. Call
`read` as needed. Remove the matching observer slot when you remove a car.
If you clone an arena and need to continue the same bot view, continue the
observer you saved with it.

The module reports demo timeout, physics availability, and boost. The demo
timeout can report `-1` one tick before a car returns to physics. The boost
observation uses the configured spawn boost on that tick. The adapter does
not supply an early respawn pose or encode RLBot packets.

Use the separate [`rlbot-rocketsim`](rlbot-rocketsim/README.md) workspace
crate for RLBot packet conversion and enrichment.

---

## From 0.2 to 0.3

### Update car-state access and replacement

`CarState` contact and previous-control fields are now private cache data.
Replace direct field reads with getters:

```rust
let grounded = state.is_on_ground();
let wheel_hits = state.wheels_with_contact();
let previous_controls = state.prev_controls();
let world_normal = state.world_contact_normal();
```

Use `set_contact_flags` to import ground and wheel flags. True wheel flags get
placeholder hit data, not measured raycasts. Use `set_prev_controls` inside
`edit_car_state_full` when replay needs prior input history. Normal
`set_car_state` sets previous controls to the current controls. The world
contact normal has a getter but no public setter. Restore a full snapshot to
preserve it.

`Arena::set_car_state` now takes a `CarCore`, not a full `CarState`. It derives
tuning from velocity and clears transient contacts. Use it for normal state
changes:

```rust
use rocketsim::CarCore;

arena.set_car_state(car_idx, CarCore::grounded(phys, 50.0));
```

Use `Arena::set_car_state_full` to restore a saved `CarState`, including its
tuning and contact/input cache. The setter clears cached body impulses. If
`snapshot` is a saved `CarState`, replace the old `set_car_state` call:

```rust
arena.set_car_state_full(car_idx, snapshot);
```

Use `Arena::edit_car_state_full` to change a full state in place.

The 0.3 API adds `CarCore` for primary car state and `CarTuning` for replay
tuning data. A `CarState` cannot be created with an external struct literal
because its cache is private. Use `CarCore` builders for normal placement, or
edit a `CarState::DEFAULT` value or a copied snapshot.

### Update direct `glam` dependencies

Public math types now use `glam` 0.34 instead of 0.33.5. Update a direct
`glam` dependency if your code passes `glam` values into RocketSim.

### Retry failed mesh initialization

Initialization now validates all supplied mesh sets before making them
available. It rejects missing, duplicate, or unknown components. A failed load
leaves no partial state. Correct the input and retry initialization. In
0.2.12, a failed load could leave initialization blocked.

### Connect to the separate viewer

`rocketsim_vis` no longer opens a renderer in the simulation process. It
connects to the separate `rocketsim-viewer` application. Install the matching
viewer release:

```sh
cargo install --locked rocketsim_viewer --version 0.3.0
```

Make `rocketsim-viewer` available on `PATH`, or set `ROCKETSIM_VIEWER` to its
executable path.

Import `ArenaVisExt` and use the fallible attach method when your application
must handle startup errors:

```rust
use rocketsim_vis::ArenaVisExt;

arena.try_set_vis_enabled(true)?;
```

This starts or reuses the viewer at the default address. Use
`try_set_net_vis(Some(address))?` to connect to a viewer you started yourself.
The non-fallible `set_vis_enabled` method reports setup errors to standard
error.

`VisInst`, `Vis`, and `backend` are removed. Custom code that used those
in-process renderer types must use the separate viewer and its transport API.

### Apply viewer controls in your simulation

The viewer sends controls, but it does not apply them to an arena. Read the
latest controls and set them before each tick. This example controls one car
and uses neutral input when no fresh message exists:

```rust
use rocketsim::CarControls;
use rocketsim_vis::ArenaVisExt;

let controls = arena
    .latest_vis_controls()
    .map_or_else(CarControls::default, |message| message.controls);
arena.set_car_controls(car_idx, controls);
arena.step_tick();
```

For multiple cars, check `message.car_index` before you apply its controls.
Handle requests from `take_vis_actions` in your own code. A request does not
run a reset, dribble, or ball launch by itself.

### Use retained debug drawings

The new `DebugRenderer` sends drawings to the separate viewer. After you
attach a viewer, use `draw_frame` for temporary marks and a named group for
persistent drawings:

```rust
use rocketsim_vis::{
    ArenaVisExt,
    debug::{Color, DebugRenderer},
};

let renderer: DebugRenderer = arena.debug_renderer().expect("viewer not attached");
renderer
    .draw_frame(|draw| {
        draw.line([0.0, 0.0, 0.0], [100.0, 0.0, 0.0])
            .color(Color::RED);
    })
    .expect("valid drawing");
renderer
    .group("target")
    .draw(|draw| {
        draw.point([0.0, 0.0, 0.0]);
    })
    .expect("valid drawing");
```

A frame drawing remains through the next simulation update and expires at the
following update. A named group persists until you replace or remove it.
