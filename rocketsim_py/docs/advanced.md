# Advanced body, contact, and RLBot v5 observations

`rocketsim.physics` exposes the retained physics bodies and the contact cache. `rocketsim.rlbot` turns car state into RLBot v5 observations. Both modules use typed Python objects. They work without collision meshes when the arena uses `GameMode.THE_VOID`.

`rocketsim.physics` and `rocketsim.rlbot`

---

## Units and limits

`rocketsim.physics` uses native Bullet units. One native unit is 50 Unreal units (uu). `physics.BT_TO_UU` is 50.0. `physics.UU_TO_BT` is the reciprocal, 1 / 50.

| Quantity | Unit | Convert to uu |
| --- | --- | --- |
| `BodyInfo.world_position`, AABB, contact positions, distances, thresholds | Native Bullet unit | Multiply by `physics.BT_TO_UU` |
| `BodyState.linear_sleeping_threshold` | Native unit per second | Multiply by `physics.BT_TO_UU` |
| `BodyState.angular_sleeping_threshold` | Radians per second | No change |
| `BodyState.interp_world_basis` | Rotation basis, no unit | No change |
| `BodyState.inv_inertia_tensor_world` | Native physics units | No public uu conversion |
| `rocketsim.rlbot` `boost` | `0..100` | No change |
| `rocketsim.rlbot` `demo_timeout` | Seconds | No change |

`physics.LIMITS` reports the build limits.

| Name | Value |
| --- | --- |
| `MAX_CONTACT_POINTS` | 4 |
| `BT_TO_UU` | 50.0 |
| `UU_TO_BT` | 1 / 50 |
| `tick_rate` | 120.0 |
| `tick_time` | 1 / 120 |

`rocketsim.rlbot` uses the spatial units of `CarState`: uu, uu/s, and radians. `boost` is `0..100`. `demo_timeout` is seconds.

`BodyInfo.world_point` takes a body-frame point and returns a world-frame point. Both use native units. `ContactPoint.local_point_a` and `local_point_b` use body frames. `pos_world_on_a`, `pos_world_on_b`, and `normal_world_on_b` use the world frame.

---

## Body handles and roster lifetime

`BodyId` is a handle for one physics body. It is not a car index. The class does not implement `int()` or `__index__`.

Use `car_body_id(arena, car_index)` to map a car index to a body handle. It returns `None` for an invalid car index. Use `ball_body_id(arena)` for the ball. Use `body_ids(arena)` for all bodies: static geometry, Dropshot tiles, the ball, and the cars.

`BodyId(index)` stores the index and does not validate it. The body functions validate the index.

`BodyId` values compare and hash by index. They work as dictionary keys and set members.

Handles belong to one arena and one body layout. Reacquire them after a roster change.

| Event | Effect | Action |
| --- | --- | --- |
| `add_car(...)` | New car body | Reacquire handles |
| `remove_car(index)` | Later body indexes shift | Reacquire handles |
| `remove_cars()` | All car bodies are removed | Reacquire handles |
| Handle index outside the body array | `IndexError` | Reacquire |
| Old in-range handle | Can name another body | Reacquire. The module cannot detect this. |
| Handle from another arena | No defined body | Do not pass it |

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=2)
first = arena.add_car(rs.Team.BLUE)
second = arena.add_car(rs.Team.ORANGE)

print(rs.physics.car_body_id(arena, first))
print(rs.physics.car_body_id(arena, second))

arena.remove_car(first)
print(rs.physics.car_body_id(arena, 0))  # Reacquire after removal.

try:
    rs.physics.body_info(arena, rs.physics.BodyId(999))
except IndexError as error:
    print(error)
```

The final `body_info` call raises `IndexError` with `body id 999 is not in this arena`.

---

## Inspect bodies without meshes

`Arena(GameMode.THE_VOID)` needs no collision meshes. The arena has the ball and the cars. Use `body_info` to read a body description.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=1)
car = arena.add_car(rs.Team.BLUE)
arena.advance(4)

ball = rs.physics.ball_body_id(arena)
car_body = rs.physics.car_body_id(arena, car)
assert car_body is not None

info = rs.physics.body_info(arena, ball)
print(info.kind)
print(info.world_position)  # Native units.
print(info.world_point(rs.Vec3.ZERO))

x, y, z = info.world_position
print(
    "ball centre in uu:",
    (
        x * rs.physics.BT_TO_UU,
        y * rs.physics.BT_TO_UU,
        z * rs.physics.BT_TO_UU,
    ),
)
```

`BodyInfo` is immutable. It contains these fields:

| Field | Meaning |
| --- | --- |
| `kind` | `UserInfoType`: `NONE`, `CAR`, `BALL`, or `DROPSHOT_TILE` |
| `world_position` | World position in native units |
| `world_basis` | Rotation basis. The columns are `x_axis`, `y_axis`, and `z_axis`. |
| `aabb_min`, `aabb_max` | World bounds in native units |
| `contact_breaking_threshold`, `contact_processing_threshold` | Thresholds in native units |
| `collision_order` | Broadphase key. It is not a body identity. |
| `world_point(local_point)` | Body-frame to world-frame conversion |

`body_info` copies the stored description. A later arena step can change the body state. Read the description again after a step when you need current values.

---

## Validate and change low-level body state

`body_state(arena, body)` reads four low-level values. `set_body_state(arena, body, state)` writes them. The write changes only these values. It does not change pose, velocity, activation, deactivation timer, or high-level car state. A later normal state setter recomputes the inverse inertia tensor and the interpolation basis from the pose.

| `BodyState` field | Meaning |
| --- | --- |
| `inv_inertia_tensor_world` | Maps world torque to angular acceleration |
| `interp_world_basis` | Interpolation rotation basis |
| `linear_sleeping_threshold` | Native units per second |
| `angular_sleeping_threshold` | Radians per second |

For `interp_world_basis`, the `Mat3` columns are the basis axes. Use `Mat3.from_rows(...)` when your input values are row-major.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=1)
car = arena.add_car(rs.Team.BLUE)
arena.advance(2)
ball = rs.physics.ball_body_id(arena)

state = rs.physics.body_state(arena, ball)
rs.physics.validate_body_state(state)
rs.physics.set_body_state(arena, ball, state)

bad = rs.physics.BodyState(
    inv_inertia_tensor_world=state.inv_inertia_tensor_world,
    interp_world_basis=state.interp_world_basis,
    linear_sleeping_threshold=-1.0,
    angular_sleeping_threshold=state.angular_sleeping_threshold,
)
try:
    rs.physics.validate_body_state(bad)
except ValueError as error:
    print(error)
```

The call `validate_body_state(bad)` raises `ValueError` with `body state field linear_sleeping_threshold is negative`. The arena does not change.

`validate_body_state(state)` checks finiteness and nonnegative thresholds. It needs no arena. `set_body_state` runs the same checks before a write.

### State mutation and checkpoints

`set_body_state` is not a checkpoint. Use these calls for state changes and checkpoints:

| Goal | Call | Notes |
| --- | --- | --- |
| Change low-level solver values | `physics.set_body_state` | Only the `BodyState` fields |
| Place a car | `Arena.place_car(car_idx, core)` | Core state. Resets transient contacts. |
| Seed a replay state | `Arena.seed_car_state(car_idx, state)` | Copies core, tuning, and cache |
| Edit selected car fields | `Arena.edit_car_state(car_idx, **changes)` | Keeps other fields and the hidden cache |
| Continue exactly | `Arena.clone()` | Physics world, contacts, events, and random generator |
| Read a public snapshot | `Arena.snapshot()` or `arena.arena_state` | Not a checkpoint |

Use `Arena.clone()` for an exact branch. A public snapshot does not contain the physics world or the contact history.

---

## Read and replace retained contacts

`contact_manifolds(arena)` reads the retained contact cache. The result includes manifolds with no points and manifolds that touch static geometry. `set_contact_manifolds(arena, manifolds)` replaces or adds manifolds.

`set_contact_manifolds(arena, manifolds)` matches a supplied manifold to a stored manifold by the unordered body pair. A supplied pair replaces or adds one manifold. A pair that is not supplied keeps its points. An empty supplied manifold clears the points of that pair.

`set_contact_manifolds` changes only the contact cache. It does not add a broadphase collision pair or activate a body. Call it between simulation steps.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=3)
car = arena.add_car(rs.Team.BLUE)
arena.advance(2)
ball = rs.physics.ball_body_id(arena)
car_body = rs.physics.car_body_id(arena, car)
assert car_body is not None

point = rs.physics.ContactPoint(
    local_point_a=rs.Vec3.ZERO,
    local_point_b=rs.Vec3.ZERO,
    pos_world_on_a=rs.Vec3.ZERO,
    pos_world_on_b=rs.Vec3.ZERO,
    normal_world_on_b=rs.Vec3.Z,
    distance=0.0,
    combined_friction=0.5,
    combined_restitution=0.0,
    applied_impulse=0.0,
    is_special=False,
)
manifold = rs.physics.ContactManifold(ball, car_body, 0.1, 0.1, (point,))
rs.physics.validate_contact_manifolds(arena, [manifold])
rs.physics.set_contact_manifolds(arena, [manifold])

for item in rs.physics.contact_manifolds(arena):
    if {item.body0, item.body1} == {ball, car_body}:
        print(item.points[0].normal_world_on_b)
```

The example writes a synthetic contact. It changes the retained cache. It does not prove that the bodies touch.

`ContactManifold` contains these fields:

| Field | Meaning |
| --- | --- |
| `body0`, `body1` | Body pair. The normal points from `body1` to `body0`. |
| `contact_breaking_threshold`, `contact_processing_threshold` | Thresholds in native units |
| `points` | Tuple of `ContactPoint`. The limit is 4. |

`ContactPoint` contains these fields:

| Field | Meaning |
| --- | --- |
| `local_point_a`, `local_point_b` | Contact point in the local frame of body 0 and body 1 |
| `pos_world_on_a`, `pos_world_on_b` | Contact point in the world frame |
| `normal_world_on_b` | Unit contact normal on body 1 |
| `distance` | Signed distance. A positive value separates the bodies. |
| `combined_friction`, `combined_restitution` | Contact coefficients |
| `applied_impulse` | Solver warm-start impulse |
| `is_special` | Special solver treatment. The arena sets it for a spherical ball contact with static world geometry. |

`validate_contact_manifolds(arena, manifolds)` checks the body IDs against the arena and checks every point. It does not change the arena. `set_contact_manifolds` runs the same checks before a write. On error, the contact state does not change.

| Condition | Exception |
| --- | --- |
| Body index outside the arena | `IndexError` |
| Same body twice, or a repeated unordered pair | `ValueError` |
| More than `MAX_CONTACT_POINTS` points | `ValueError` |
| Non-finite value, non-unit normal, or negative impulse | `ValueError` |
| Invalid threshold | `ValueError` |

Use `Arena.clear_persistent_manifolds()` to clear all contacts. `rocketsim.physics` does not expose a clear-all function.

---

## RLBot v5 observations

`rocketsim.rlbot` targets RLBot v5 and follows `rocketsim::rlbot::v5`. `RLBOT_VERSION` is 5. The module does not import the `rlbot` client and does not open a socket.

Create one `CarObserver` for each car. Call `update` one time after each `Arena.step` or `Arena.advance`. Read the result with `read`.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=4)
car = arena.add_car(rs.Team.BLUE)
observer = rs.rlbot.CarObserver()

arena.advance(1)
observer.update(arena.car_state(car), arena.config.mutators)
print(observer.read())

arena.demolish_car(car)
observer.update(arena.car_state(car), arena.config.mutators)
print(observer.read())  # physics_available=False, demo_timeout=0.0

for _ in range(400):
    if observer.read().physics_available:
        break
    arena.advance(1)
    observer.update(arena.car_state(car), arena.config.mutators)
else:
    raise RuntimeError("car did not respawn")

print(observer.read())
```

The observation rules use the public `CarState` fields.

The loop uses 400 ticks. The default respawn delay is 3 seconds at 120 ticks per second, so the wait needs 360 ticks.

The `mutators` argument supplies the respawn delay and the spawn boost amount.

| Call | Meaning |
| --- | --- |
| `CarObserver()` | New observer for a newly spawned car |
| `update(state, mutators)` | One simulated tick |
| `read()` | Last observation. It does not add a tick. |
| `reset()` | New spawn history |
| `clone()` or `copy.copy(observer)` | Independent copy |
| `boost_history()` | Copy of the boost history |
| `BoostHistory.update(state, spawn_boost)` | One tick. Returns the new value. |
| `BoostHistory.read()` | Last value. It does not add a tick. |
| `BoostHistory.reset()` | New spawn history |
| `BoostHistory.clone()` | Independent copy |

`CarObservation` contains these fields:

| Field | Meaning |
| --- | --- |
| `physics_available` | True when the car is not demolished |
| `demo_timeout` | Seconds until respawn, or `NO_DEMO_TIMEOUT` |
| `boost` | `0..100` from the caller-owned history |

| Name | Value |
| --- | --- |
| `RLBOT_VERSION` | 5 |
| `NO_DEMO_TIMEOUT` | -1.0 |
| `NEW_CAR_BOOST` | 33.3 |
| `CarObservation.NEW_CAR` | Observation of a newly spawned car |

`rlbot.physics_available(state)` and `rlbot.demo_timeout(state, respawn_delay)` are also standalone functions. `respawn_delay` is `MutatorConfig.respawn_delay` in seconds.

### Demo ticks

`physics_available` and `demo_timeout` are separate facts.

| Tick | `physics_available` | `demo_timeout` | `boost` |
| --- | --- | --- | --- |
| Demolition tick | False | 0.0 | 0.0 |
| Last demo tick | False | -1.0 | Spawn boost, rounded up by the history |
| Respawn tick | True | -1.0 | History value |

A demolished car reports `0` boost while more than one tick remains.

### Roster and observer slots

Keep the observer slots in the same order as the arena roster. Remove the observer at the same index as a removed car. The other observers then stay bound to the same cars.

Start a new observer when you place or seed a car without matching observation history.

`Arena.clone()` does not copy observers. Clone the observer too.

---

## Branch, reset, and history

```python
import copy
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=5)
car = arena.add_car(rs.Team.BLUE)
arena.set_car_boost(car, 50.0)
arena.advance(1)

observer = rs.rlbot.CarObserver()
observer.update(arena.car_state(car), arena.config.mutators)

branch = arena.clone()
observer_copy = copy.copy(observer)

history = observer.boost_history()
history.reset()
print(history.read(), observer.read().boost)

observer.reset()
print(observer.read() == rs.rlbot.CarObservation.NEW_CAR)
```

`branch` and `observer_copy` are independent copies. For each branch, call `advance` on the arena and `update` on the matching observer. `history` is a copy. `history.reset()` does not change `observer`. `observer.reset()` returns the observer to the spawn observation.

One update covers all skipped time as one step. The per-tick boost drain is not replayed for the skipped ticks. A repeated update for the same state counts as an extra tick. The boost history uses a fixed `0..100` scale. It does not model a custom `MutatorConfig.car_max_boost_amount`.

---

## Reference

### Physics functions

| Function | Signature |
| --- | --- |
| `body_ids` | `body_ids(arena: Arena) -> tuple[BodyId, ...]` |
| `ball_body_id` | `ball_body_id(arena: Arena) -> BodyId` |
| `car_body_id` | `car_body_id(arena: Arena, car_index: int) -> BodyId \| None` |
| `body_info` | `body_info(arena: Arena, body: BodyId) -> BodyInfo` |
| `body_state` | `body_state(arena: Arena, body: BodyId) -> BodyState` |
| `set_body_state` | `set_body_state(arena: Arena, body: BodyId, state: BodyState) -> None` |
| `validate_body_state` | `validate_body_state(state: BodyState) -> None` |
| `contact_manifolds` | `contact_manifolds(arena: Arena) -> tuple[ContactManifold, ...]` |
| `set_contact_manifolds` | `set_contact_manifolds(arena: Arena, manifolds: Iterable[ContactManifold]) -> None` |
| `validate_contact_manifolds` | `validate_contact_manifolds(arena: Arena, manifolds: Sequence[ContactManifold]) -> None` |

`ArenaPhysics(arena)` provides the same calls as methods.

### Physics types

| Type or member | Definition |
| --- | --- |
| `BodyId(index: int)` | Handle with `.index: int` |
| `BodyInfo` | `kind`, `world_position`, `world_basis`, `aabb_min`, `aabb_max`, `contact_breaking_threshold`, `contact_processing_threshold`, `collision_order` |
| `BodyInfo.world_point(local_point)` | Returns `Vec3` in the world frame |
| `BodyState(inv_inertia_tensor_world: Mat3, interp_world_basis: Mat3, linear_sleeping_threshold: float, angular_sleeping_threshold: float)` | Low-level body values |
| `ContactPoint(local_point_a, local_point_b, pos_world_on_a, pos_world_on_b, normal_world_on_b, distance, combined_friction, combined_restitution, applied_impulse, is_special)` | One contact point |
| `ContactManifold(body0: BodyId, body1: BodyId, contact_breaking_threshold: float, contact_processing_threshold: float, points: tuple[ContactPoint, ...])` | One contact manifold |
| `PhysicsLimits` | `LIMITS` fields: `max_contact_points`, `bt_to_uu`, `uu_to_bt`, `tick_rate`, `tick_time` |

Vector fields use `Vec3`. Matrix fields use `Mat3`. Scalar fields use `float`. `is_special` uses `bool`.

### RLBot functions and types

| Name | Signature |
| --- | --- |
| `physics_available` | `physics_available(state: CarState) -> bool` |
| `demo_timeout` | `demo_timeout(state: CarState, respawn_delay: float) -> float` |
| `CarObservation` | `CarObservation(physics_available: bool, demo_timeout: float, boost: float)` |
| `BoostHistory` | `BoostHistory()`, `new_car() -> BoostHistory`, `update(state: CarState, spawn_boost: float) -> float`, `read() -> float`, `reset() -> None`, `clone() -> BoostHistory`, `value: float` |
| `CarObserver` | `CarObserver()`, `update(state: CarState, mutators: MutatorConfig) -> None`, `read() -> CarObservation`, `reset() -> None`, `clone() -> CarObserver`, `boost_history() -> BoostHistory` |

`Vec3`, `Mat3`, `UserInfoType`, `CarState`, and `MutatorConfig` are defined in `rocketsim_py/python/rocketsim/_types.py`. The package root re-exports them.

---

## Limits of this guide

- `physics.set_body_state` is not a checkpoint. Use `Arena.clone()` for an exact branch.
- `contact_manifolds` is a cache. Collision dispatch can replace it after a step.
- A `BodyId` has no stable identity across roster edits. Reacquire handles after every roster change.
- `rocketsim.rlbot` targets v5 only. It does not connect to a client.
- The boost history uses a fixed `0..100` scale. It does not model a custom maximum boost.
- A skipped tick counts as one update. A repeated update for the same state counts as an extra tick.
- The observation does not model a pending spawn pose, a spawn slot override, or a boost hold from a pad that reappears under a car.
- The examples use `THE_VOID`. Other game modes need `rocketsim.init(...)` before arena creation.
- The raw native classes are private. Use the typed wrappers in `rocketsim.physics` and `rocketsim.rlbot`.
- `BodyInfo.world_point` needs an instance from `body_info`. A directly constructed `BodyInfo` has no native transform handle.

`simulation.md` covers normal arena control. `visualization.md` covers viewer transport and debug drawing.
