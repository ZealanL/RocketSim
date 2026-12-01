# Migrate Python code from RocketSim v2

Version 3 uses a Rust engine and a new Python API. The distribution is still
`rocketsim`. Do not install v2 and v3 in the same environment. Keep the v2
version pinned until you can update and test your application.

| Task | In v3 |
| --- | --- |
| Import the package | `import rocketsim as rs` |
| Load collision meshes | Call `rs.init(path)` before you create a mesh-backed arena. |
| Add a car | `arena.add_car(rs.Team.BLUE)` returns a car index, not a live car object. |
| Read the car | `arena.car_state(index)` returns a state value. |
| Place the car | `arena.place_car(index, rs.CarCore(...))` sets the pose and resets transient state. |
| Edit part of the car state | `arena.edit_car_state(index, boost=60.0)` writes selected fields. |
| Drive the car | `arena.set_car_controls(index, rs.CarControls(...))` sets inputs for subsequent ticks. |
| Read the ball | `arena.ball_state` returns a state value. |
| Advance time | `arena.step(n)` returns events. `arena.advance(n)` skips Python event conversion. |
| Open a viewer | Use `rocketsim.vis` with the separate `rocketsim-viewer` executable. |

## Update a loop

```python
import rocketsim as rs

arena = rs.Arena(rs.GameMode.THE_VOID)
index = arena.add_car(rs.Team.BLUE)
arena.set_car_controls(index, rs.CarControls(throttle=1.0))
arena.advance(120)
print(arena.car_state(index).position)
```

Remove any stored car indices that no longer refer to the intended car after
a roster change. An index does not follow a car when a lower index is removed.
Update routines that used car objects to pass an arena and a current index.

Replace callbacks with event handling after `arena.step(n)`. The engine
reports contacts and pickups as typed events. Use `arena.is_ball_scored()` to
check for a goal. Your application still owns scoring and resets.

## Check the change

Use explicit seeds when you compare runs. Do not assume identical physics
between the Rust and C++ versions. Compare outcomes that matter to your
application, such as a shot trajectory or a scripted kickoff. Read
[Simulation](simulation.md) for state and unit rules. Read
[Visualization](visualization.md) to add viewer controls and retained drawings.
