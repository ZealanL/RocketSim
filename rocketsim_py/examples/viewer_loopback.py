"""Send controls and read frames through the loopback viewer protocol.

This example needs no collision meshes, viewer binary, or display. Run it
from the repository root after you install the package:

    uv run --no-project python rocketsim_py/examples/viewer_loopback.py
"""

from __future__ import annotations

import time

import rocketsim
from rocketsim import vis

TIMEOUT_SECONDS = 5.0


def wait_for_frame(
    listener: vis.ViewerListener,
    pacer: vis.TickPacer,
    arena: rocketsim.Arena,
    minimum_tick: int = 1,
) -> vis.Snapshot:
    """Step the arena until the listener receives a frame at the requested tick."""
    deadline = time.monotonic() + TIMEOUT_SECONDS
    while time.monotonic() < deadline:
        arena.advance(pacer.wait())
        snapshot = listener.snapshot()
        if (
            snapshot.frame is not None
            and snapshot.frame.state.tick_count >= minimum_tick
        ):
            return snapshot
    raise TimeoutError("the listener did not receive a frame")


def main() -> None:
    arena = rocketsim.Arena(rocketsim.GameMode.THE_VOID)
    car = arena.add_car(rocketsim.Team.BLUE)
    pacer = vis.TickPacer()

    with (
        vis.ViewerListener("127.0.0.1:0") as listener,
        vis.connect(arena, listener.local_addr) as session,
    ):
        snapshot = wait_for_frame(listener, pacer, arena)
        control = vis.ControlMsg(
            car_index=car,
            controls=rocketsim.CarControls(throttle=1.0, boost=True),
            buttons=vis.ACTION_RESET,
        )
        # A reconnect must not send this request to another simulation.
        if not listener.send_controls(control, generation=snapshot.generation):
            raise RuntimeError("the listener rejected the control message")

        deadline = time.monotonic() + TIMEOUT_SECONDS
        actions = 0
        while time.monotonic() < deadline:
            arena.advance(pacer.wait())
            received = session.latest_controls()
            actions |= session.take_actions()
            if received is not None and actions & vis.ACTION_RESET:
                break
        else:
            raise TimeoutError(
                "the session did not receive controls and the reset action"
            )

        assert received.car_index == car
        assert received.controls == control.controls
        arena.set_car_controls(car, received.controls)
        snapshot = wait_for_frame(listener, pacer, arena, arena.tick_count + 1)
        assert snapshot.frame is not None
        state = snapshot.frame.state
        assert state.num_cars == 1
        print(f"Car {car}: throttle={received.controls.throttle}, reset requested")
        print(f"Received tick {state.tick_count} with {state.num_cars} car")


if __name__ == "__main__":
    main()
