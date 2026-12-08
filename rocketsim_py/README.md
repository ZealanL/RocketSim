# RocketSim v3 for Python

Use `rocketsim` to simulate Rocket League without starting the game. The
package contains the Rust physics engine and the connection to a separate
viewer. It does not need a graphics library, a C++ compiler, or NumPy.

The Python distribution is `rocketsim`. Version `3.0.0a1` starts the v3 Python
API. It is not a drop-in update for the v2 C++ bindings. See
`rocketsim.__engine_version__` for the version of the Rust engine.

| Task | Guide |
| --- | --- |
| Set up an arena, edit state, and run a batch | [Simulation](docs/simulation.md) |
| Connect a viewer, receive controls, and draw | [Visualization](docs/visualization.md) |
| Inspect solver state or read RLBot observations | [Advanced physics and RLBot](docs/advanced.md) |
| Update code that used the C++ bindings | [Migrate from v2](docs/migrate-v2.md) |

The [examples](examples/) run without meshes or a display. Use `help()` for
signatures and field documentation at the Python prompt.

## Run a simulation

Once the prerelease is on PyPI, select it explicitly in your project:

```sh
uv add 'rocketsim==3.0.0a3'
```

Use the source build steps below to try it before release.

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID, seed=7)
car = arena.add_car(rs.Team.BLUE)
arena.set_car_controls(car, rs.CarControls(throttle=1.0))

for event in arena.step(120):
    match event:
        case rs.CarHitBall(tick=tick, car_index=index):
            print(f"Car {index} hit the ball on tick {tick}")

print(arena.car_state(car).position)
```

`THE_VOID` has no arena hull. It does not need collision meshes. For other
modes, supply your mesh directory to `rs.init(path)`. You can also supply
`.cmf` byte buffers with `rs.init_from_memory`. Load all required modes on the
first successful call. A later call does not replace the loaded sets. You can
retry a failed call. Use `rs.loaded_mesh_modes()` to see which modes you can
create. The package does not include the mesh files.

Each tick advances the simulation by `1/120` second. `step(n)` returns copied
events from all `n` ticks. `advance(n)` skips conversion to Python events.
Controls stay active until you replace them. Release `jump` before pressing it
again. `is_ball_scored()` reports a goal. It does not update a score or reset
play.

A car index is a roster position. Removing a car can change later indices.
State reads are independent values. Use `edit_car_state` to update selected
fields. Use `place_car` to place or reset a car. Use `seed_car_state` to seed
public state and the cache carried by that state. `arena.snapshot()` is not a
physics checkpoint. Use `arena.clone()` for exact in-memory continuation.
The clone does not inherit the viewer session.

Use `rocketsim.physics` to read and write retained manifolds and solver body
state in Bullet units. Other simulation calls use Unreal units for position
and radians per second for angular velocity. Use `rocketsim.rlbot` for the
caller-owned RLBot v5 car observer. It does not connect to an RLBot client.

## View an arena

Start a matching `rocketsim-viewer` before you connect, or use `vis.launch`
to start it explicitly. The wheel does not install the viewer.

```python
from rocketsim import vis

with vis.connect(arena) as session:
    debug = session.debug_renderer()
    if debug is not None:
        with debug.draw_group("axis") as draw:
            draw.line((0, 0, 0), (0, 0, 100), color=vis.Color.GREEN)

    pacer = vis.TickPacer()
    for _ in range(120):
        arena.advance(pacer.wait())
```

The session receives controls but does not apply them. Check
`session.latest_controls()` before applying input. When it returns `None`,
apply neutral controls if the viewer is the current input source. Consume
one-shot actions with `session.take_actions()` and custom action names with
`session.take_custom_actions()`.

Use `vis.DebugRenderer()` to build a retained scene without a connection.
Use `vis.ViewerListener` to implement a viewer without the graphical program.
Use one listener snapshot for the frame, scene, drawing state, and control
generation. See `rocketsim.vis.protocol` for the byte codecs. The protocol has
no authentication or encryption. Use loopback or a trusted network.

## Use threads

The bindings release the GIL during native stepping and other long native
operations. On free-threaded CPython, importing `rocketsim` does not enable
the GIL. Use a separate arena and buffer set for each simultaneous worker, or
use `step_many` and `advance_many` to run a native batch. Access the same arena
or buffer set from only one operation at a time. Concurrent access that
conflicts with a simulation borrow raises `RuntimeError`.

A viewer session can close while its arena steps. Close listeners and sessions
with `with` or `close()` so their workers stop when you finish.

## Build and test from source

From this directory, run:

```sh
uv sync --python 3.11
uv run pytest
uv build
```

Source builds need the Rust version in the workspace `Cargo.toml`. Wheels for
the normal CPython build use the stable ABI for 3.11 and later. The
free-threaded CPython 3.14 build needs its own wheel. The free-threaded 3.15
build uses the `abi3t` stable ABI. CI builds the free-threaded wheels on Linux
x86-64. Free-threaded CPython 3.13, PyPy, and subinterpreters are not supported.

The default tests need no display or meshes. To run the opt-in mesh test, set
`ROCKETSIM_PY_COLLISION_MESHES` to a local directory with the required `.cmf`
sets. Use an absolute path.
