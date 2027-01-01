# Running a RocketSim simulation from Python

`rocketsim` runs Rocket League physics without a window. Start with `GameMode.THE_VOID` to run without collision meshes. Load meshes only when you need a real arena.

`rocketsim_py/python/rocketsim/`

---

## Workflow

1. Load collision meshes if the game mode is not `THE_VOID`.
2. Create an `Arena` with a game mode and optional seed.
3. Add cars. Keep the returned car indices.
4. Reset to a kickoff with `reset_to_random_kickoff()` when you start from a game state.
5. Set controls, step the arena, and read events and state.
6. Reset to a kickoff after a goal. The arena does not keep the score.

---

## First run without meshes

The car and ball start at the same point. `THE_VOID` has no arena hull, so the first tick reports one car-ball contact.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=7)
car_idx = arena.add_car(rs.Team.BLUE)

point = rs.Vec3(0.0, 0.0, 100.0)
arena.place_car(car_idx, rs.CarCore.aerial(rs.PhysState(pos=point)))
arena.set_ball_state(rs.BallState(phys=rs.PhysState(pos=point)))
arena.wake_ball()

for event in arena.step():
    match event:
        case rs.CarHitBall(car_index=hit_car):
            print(f"tick {event.tick}: car {hit_car} hit the ball")
        case _:
            pass
```

The example prints `tick 1: car 0 hit the ball`. Use the full runnable file at `rocketsim_py/examples/simulate.py` for the controls and snapshot steps.

---

## Game modes and mesh initialization

`GameMode` has six values.

| Value | Mesh set |
| --- | --- |
| `GameMode.SOCCAR` | Soccar |
| `GameMode.HEATSEEKER` | Soccar |
| `GameMode.SNOWDAY` | Soccar |
| `GameMode.HOOPS` | Hoops |
| `GameMode.DROPSHOT` | Dropshot |
| `GameMode.THE_VOID` | None |

Load meshes from a folder with `init`:

```python
import rocketsim as rs

rs.init()  # Uses rs.ARENA_MESH_BASE_PATH.
# To choose another folder, pass its path:
# rs.init("/path/to/collision_meshes", silent=False)
```

The folder contains one subfolder for each mesh set: `soccar/`, `hoops/`, and `dropshot/`. Supply compatible `.cmf` files. The package does not include them.

Load meshes from memory with `init_from_memory`:

```python
rs.init_from_memory(
    {rs.GameMode.SOCCAR: soccar_cmf_bytes},
    local_frames=None,
    silent=True,
)
```

`soccar_cmf_bytes` is a sequence of `.cmf` byte buffers. Each supplied mode needs every known component exactly once. Unknown components are skipped. Duplicate or missing components fail.

`local_frames` is optional. It maps `(game_mode, mesh_hash)` to `(translation, vertices)`. Use it when you have exact component-local vertices.

A successful call runs once per process. Later calls return without replacing the loaded meshes. A failed call publishes no meshes. Correct the input and call again.

Check the state and inspect meshes with:

```python
rs.is_initialized()
rs.loaded_mesh_modes()
rs.collision_mesh_info(rs.GameMode.SOCCAR)
rs.get_arena_collision_mesh_files(rs.GameMode.SOCCAR)  # Alias.
```

`loaded_mesh_modes()` always includes `GameMode.THE_VOID`. The other modes appear after their meshes load.

`MeshFileInfo` contains `hash`, `num_vertices`, `num_triangles`, `component_translation`, and `has_local_frame`. `component_translation` uses Bullet units. Multiply it by 50 to get Unreal units. `collision_mesh_info` returns an empty list for `THE_VOID`. It raises `FileNotFoundError` for a mode that is not loaded.

---

## Ticks, events, and controls

The simulation runs at 120 ticks per second (`TICK_RATE`). One tick is `1 / 120` seconds (`TICK_TIME`).

| Call | Result |
| --- | --- |
| `arena.step(ticks=1)` | Steps all ticks. Returns every event from every tick. |
| `arena.advance(ticks=1)` | Steps all ticks. Creates no Python events. |
| `arena.last_step_events` | Events from the last tick only. |
| `arena.tick_count` | Number of ticks simulated. |

Every event has a `tick` field. Event values are immutable typed objects. The event types are `BallHitWorld`, `CarHitBall`, `CarHitCar`, `CarHitWorld`, `CarPickupBoost`, and `CarLanded`.

Use `step` when you need events. Use `advance` in training loops that only need state.

Controls stay active until you replace them:

```python
arena.set_car_controls(
    car_idx,
    rs.CarControls(throttle=1.0, steer=-0.5, pitch=0.0),
)
arena.step()

arena.set_car_controls(car_idx, rs.CarControls.DEFAULT)
```

`jump` uses the rising edge. Release `jump` before you press it again. `boost` and `handbrake` stay active while they are `True`. Analog axes are normally in `-1..1`. The arena stores the supplied values raw. Physics consumers clamp them.

---

## Units, axes, and rotation layout

- Positions and dimensions use Unreal units (uu). `BT_TO_UU` is 50, so 50 uu is 1 m.
- Linear velocity uses uu per second.
- Angular velocity uses radians per second.
- `+X` is forward. `+Z` is up.
- Blue defends `-Y`. Orange defends `+Y`.

`Vec3` has `x`, `y`, and `z`. It is frozen and iterable.

`Mat3` stores matrix columns:

- `x_axis`: forward
- `y_axis`: right
- `z_axis`: up

The flat form uses column order:

```text
[x_axis.x, x_axis.y, x_axis.z,
 y_axis.x, y_axis.y, y_axis.z,
 z_axis.x, z_axis.y, z_axis.z]
```

`PhysState` uses the canonical names `position`, `rotation`, `velocity`, and `angular_velocity`. It also accepts the aliases `pos`, `rot_mat`, `vel`, and `ang_vel`.

---

## Configuration, mutators, and car bodies

Use `Arena` for Soccar defaults and a seed override:

```python
arena = rs.Arena(rs.GameMode.SOCCAR, seed=42)
```

Use `ArenaConfig` for the broadphase, mutators, custom pads, or ball rotation:

```python
config = rs.ArenaConfig(
    game_mode=rs.GameMode.HOOPS,
    mem_weight_mode=rs.ArenaMemWeightMode.LIGHT,
    rng_seed=42,
)
arena = rs.Arena.from_config(config)
```

`ArenaConfig` has `with_mutators`, `with_mem_weight_mode`, `with_min_pos`, `with_max_pos`, `with_max_aabb_len`, `with_no_ball_rot`, `with_ball_rotation`, `with_custom_boost_pads`, and `with_rng_seed`. `ArenaConfig.new(mode)` returns the stock config for a mode.

Mutators change physics and rules without rebuilding the arena:

```python
mutators = rs.MutatorConfig.new(rs.GameMode.SOCCAR)
arena.set_mutator_config(
    mutators.replace(
        gravity=rs.Vec3(0.0, 0.0, -650.0),
        unlimited_flips=True,
        car_max_boost_amount=100.0,
    )
)
```

`MutatorConfig` also controls boost pad amounts, recharge, demo mode, team demos, ball drag, masses, and jump values. Read `arena.config.mutators` when you need the active values.

Use a stock body or a custom body:

```python
octane = arena.add_car(rs.Team.BLUE, rs.CarBodyConfig.OCTANE)
dominus = arena.add_car(rs.Team.ORANGE, rs.CarBodyConfig.DOMINUS)
```

The stock bodies are `OCTANE`, `DOMINUS`, `PLANK`, `BREAKOUT`, `HYBRID`, `MERC`, and `PSYCLOPS`. Use `CarBodyConfig.custom(...)` with `WheelPairConfig` values when you need your own hitbox and wheels. Use `with_dodge_deadzone` or `with_respawn_height_uu` to change one field. `body=None` selects `CarBodyConfig.OCTANE`.

---

## Reading state and immutable values

```python
car = arena.car_state(car_idx)
print(car.position, car.velocity, car.boost)

ball = arena.ball_state
print(ball.position, ball.velocity)

state = arena.snapshot()  # Same public data as arena.arena_state.
print(state.tick_count, state.num_cars)
```

`car_state` returns a `CarState`. It has `position`, `rotation`, `velocity`, `angular_velocity`, `boost`, `controls`, jump and flip flags, timers, and demo flags. `ball_state` returns a `BallState` with `phys`, `activation_state`, `deactivation_time`, `hs_info`, and `ds_info`.

`car_info(car_idx)` returns `CarInfo` with `index`, `team`, and `config`. `car_controls(car_idx)` returns the raw controls stored for the car.

All value objects are frozen. Change a value by creating a new one:

```python
new_phys = car.phys.replace(position=rs.Vec3(0.0, 0.0, 300.0))
```

A new value is not applied to the arena. Use a state setter or an edit call.

`snapshot()` returns `ArenaState` with `game_mode`, `tick_count`, `cars`, `ball`, `boost_pads`, and `tile_states`. `cars` holds `(CarInfo, CarState)` pairs. `boost_pads` holds `(BoostPadConfig, BoostPadState)` pairs. `tile_states` is `None` outside Dropshot. A snapshot is not a checkpoint. It has no physics world and no contact history.

---

## Place, seed, and edit state

| Need | Call | Behavior |
| --- | --- | --- |
| Place a car | `place_car(car_idx, core)` | Takes `CarCore`. Resets transient contacts and demo attribution. |
| Import a replay state | `seed_car_state(car_idx, state)` | Takes `CarState`. Keeps supplied tuning and cache. Keeps internal contacts. |
| Change selected fields | `edit_car_state(car_idx, **changes)` | Updates only supplied fields. Keeps the hidden contact cache. |
| Change ball fields | `edit_ball_state(**changes)` | Updates only supplied ball fields. |

```python
core = rs.CarCore.grounded(
    rs.PhysState(position=rs.Vec3(0.0, 0.0, 17.0)),
    33.0,
)
arena.place_car(car_idx, core)

arena.edit_car_state(car_idx, boost=100.0)
arena.edit_ball_state(deactivation_time=0.0)
```

`edit_car_state` uses the state field names: `phys`, `controls`, `has_jumped`, `boost`, and the other public `CarState` fields. The hidden cache is preserved and cannot be edited. `edit_ball_state` uses `phys`, `hs_info`, `ds_info`, `tick_count_since_kickoff`, `activation_state`, and `deactivation_time`.

Call `refresh_car_contacts(car_idx)` after a place when the next tick needs contacts before it starts. Call `refresh_car_contact_state(car_idx)` after a continuous correction. Use `reset_car_transient_contacts(car_idx)` for planning reuse. Call `clear_persistent_manifolds()` after a far teleport when old contacts must not carry over.

Use `wake_ball()` after a ball state edit that must resume motion. Use `sleep_ball()` to stop the ball and keep it asleep until a collision or `wake_ball()` changes it.

Use `clone()` for an exact continuation:

```python
branch = arena.clone()
branch.step(4)
```

The clone copies the physics world, contacts, events, and random generator. `copy.copy(arena)` and `copy.deepcopy(arena)` also clone. Use `snapshot()` for logging or display, not for resuming a simulation.

---

## Car indices and removal

`add_car` returns the arena index.

```python
blue = arena.add_car(rs.Team.BLUE)
orange = arena.add_car(rs.Team.ORANGE)
```

`remove_car(blue)` removes the car and shifts every later index down by one. Update stored indices after a removal. Old events and snapshots keep their old indices. Do not use those indices with the changed arena.

`remove_cars()` removes all cars. Every old index becomes invalid. The next `add_car` returns `0`.

`demolish_car(idx)` starts the demo respawn timer. `respawn_car(idx)` respawns a car at a team respawn pad.

`num_cars()` and `len(arena)` return the car count.

---

## Boost pads and Dropshot tiles

Boost pads exist in Soccar, Heatseeker, Snowday, and Hoops. `THE_VOID` and Dropshot have no pads.

```python
print(arena.num_boost_pads())
config = arena.boost_pad_config(0)
state = arena.boost_pad_state(0)
print(config.position, config.is_big, state.cooldown)

arena.edit_boost_pad_state(0, cooldown=1.0, touching_car_indices=())
```

`BoostPadState` has `cooldown` and `touching_car_indices`. `touching_car_idxs` is an alias. `is_active()` is true when `cooldown <= 0`.

`boost_pad_states()` and `boost_pad_configs()` return all pads in pad order. A pad call outside a pad mode raises `ValueError`.

Dropshot tiles exist only in Dropshot. The grid has 70 tiles per team.

```python
dropshot = rs.Arena(rs.GameMode.DROPSHOT)
print(dropshot.num_tiles())
tiles = dropshot.tile_states()
print(tiles.blue, tiles.orange)

dropshot.edit_tile_states(states=rs.TileStates.DEFAULT.states)
```

`TileStates.states` holds two rows: Blue first, Orange second. Each row has 70 tiles. Values are `TileDamageState.FULL`, `TileDamageState.DAMAGED`, or `TileDamageState.BROKEN`. A broken tile stops collision. A tile call outside Dropshot raises `ValueError`.

`ball_state.ds_info` holds the Dropshot charge as a `DropshotInfo`:

| Field | Meaning |
| --- | --- |
| `charge_level` | Damage level: 1, 2, or 3 |
| `accumulated_hit_force` | Force in uu/s that the ball absorbed since the last tile damage |
| `recent_hit_force` | Force in uu/s that the ball absorbed recently. It decays with time and limits the force that the next hit can add |
| `y_target_dir` | Side that the ball can damage: `-1` for Blue, `1` for Orange, `0` for none |
| `last_damage_tick` | Arena tick of the last tile damage, or `None` |
| `charge_reset_tick` | Arena tick when the current charge started, or `None` |
| `last_hit_car_idx` | Last car that hit the ball in this charge, or `None` |

To move a charge to another arena, clear `charge_reset_tick` and `last_hit_car_idx`. They refer to the ticks and cars of the original arena.

---

## Rays and overlap tests

```python
query = rs.RaycastQuery(
    start=rs.Vec3(0.0, 0.0, 1000.0),
    end=rs.Vec3(0.0, 0.0, -1000.0),
    include_dynamics=False,
)
hit = arena.cast_ray(query)
if hit is not None:
    print(hit.hit_point, hit.hit_normal, hit.hit_fraction, hit.user_info)

hits = arena.cast_rays([query, query])
blocked = arena.overlap(rs.PhysState(pos=rs.Vec3(0.0, 0.0, 50.0)))
blocked_by_car = arena.overlap(
    rs.PhysState(pos=rs.Vec3(0.0, 0.0, 50.0)),
    rs.CarBodyConfig.OCTANE,
    include_dynamics=True,
)
```

`RaycastQuery` uses `start` and `end`. The aliases `from_` and `to` are also accepted. `cast_ray` returns `None` on a miss. `cast_rays` keeps the query order. It runs four queries at a time, so a multiple of four is fastest.

`overlap` tests a ball placement by default. Set `include_dynamics=True` to check cars. The query ignores the current ball because placement replaces it. Pass a `CarBodyConfig` to test a car hitbox instead. A car query with dynamics enabled also checks the ball. A `False` result means no overlap at that transform. It does not prove that a path is clear. `test_collision` is an alias.

---

## Batched stepping, buffers, and threads

```python
arenas = [rs.Arena(rs.GameMode.THE_VOID, seed=seed) for seed in range(4)]
for arena in arenas:
    arena.add_car(rs.Team.BLUE)

events_per_arena = rs.step_many(arenas, 4)
rs.advance_many(arenas, 1)
```

`step_many` steps the arenas with the current Rayon pool when the list has two or more arenas. It preserves input order. It returns one event list for each arena. Events from every tick are included. `advance_many` uses the same path and creates no events.

Do not pass the same arena twice. `step_many` holds an exclusive borrow of each arena until it returns.

`ArenaBuffers` reuses native step storage:

```python
buffers = rs.ArenaBuffers()
arena.step(4, buffers=buffers)
arena.advance(1, buffers=buffers)
```

Use one `ArenaBuffers` object on one thread at a time. A copy or `clone()` allocates fresh storage.

The thread contract is:

- One `Arena` takes one call at a time.
- One `ArenaBuffers` takes one call at a time.
- Independent arenas can run in different threads.
- A conflicting native borrow raises `RuntimeError`.

---

## API lookup

| Task | Call |
| --- | --- |
| Create an arena | `Arena(game_mode, seed=None)` |
| Create from config | `Arena.from_config(config)` |
| Load meshes | `init(path, silent=True)` |
| Load meshes from bytes | `init_from_memory(meshes, local_frames=None, silent=True)` |
| Check mesh state | `is_initialized()`, `loaded_mesh_modes()` |
| Inspect meshes | `collision_mesh_info(mode)` |
| Add or remove cars | `add_car(team, body=None)`, `remove_car(idx)`, `remove_cars()` |
| Start play | `reset_to_random_kickoff(seed=None)` |
| Check a goal | `is_ball_scored()` |
| Read state | `car_state(idx)`, `ball_state`, `snapshot()` |
| Write state | `place_car`, `seed_car_state`, `edit_car_state`, `edit_ball_state` |
| Set controls | `set_car_controls(idx, controls)` |
| Step | `step(ticks, buffers=None)` |
| Advance | `advance(ticks, buffers=None)` |
| Batch step | `step_many(arenas, ticks)`, `advance_many(arenas, ticks)` |
| Pads | `boost_pad_state`, `edit_boost_pad_state` |
| Tiles | `tile_states`, `edit_tile_states` |
| Queries | `cast_ray`, `cast_rays`, `overlap` |
| Continue exactly | `clone()`, `copy.copy(arena)` |

---

## Limits of this guide

The package does not include collision meshes. Supply compatible meshes for the modes you use.

`THE_VOID` has no arena hull, boost pads, or tiles. A raycast in Soccar can hit geometry that a raycast in `THE_VOID` cannot.

`snapshot()` is not a checkpoint. Use `clone()` to continue a simulation exactly.

The arena does not keep score. Check `is_ball_scored()` and call `reset_to_random_kickoff()` when your game needs a reset.

This guide covers headless simulation. Viewer transport and debug drawing use the separate `rocketsim.vis` API. See `visualization.md`.
