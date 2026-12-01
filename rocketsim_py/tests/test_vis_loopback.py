"""TCP loopback tests for controls, actions, and retained drawings."""

from __future__ import annotations

import pytest
from rocketsim.vis import ViewerListener, protocol
from rocketsim.vis.debug import DebugStaleHandleError, Lifetime
from rocketsim.vis.protocol import ControlMsg, CustomActionDef

from rocketsim import CarControls, vis


def test_loopback_controls_actions_and_drawings(
    make_arena, wait_until, wait_for_snapshot
):
    """One loopback session carries controls, actions, and drawing lifetime."""
    arena = make_arena(seed=41)

    with ViewerListener("127.0.0.1:0") as listener:
        host, port = listener.local_addr.rsplit(":", 1)
        assert host == "127.0.0.1"
        assert int(port) > 0
        with vis.connect(arena, listener.local_addr) as session:
            connected = wait_for_snapshot(listener, lambda snapshot: snapshot.connected)
            generation = connected.generation
            wait_until(lambda: session if session.connected else None)

            arena.step(1)
            framed = wait_for_snapshot(
                listener, lambda snapshot: snapshot.frame is not None
            )
            assert framed.frame is not None
            assert framed.frame.state.num_cars == 1
            assert framed.scene is not None
            assert framed.scene.game_mode == "thevoid"

            session.set_custom_actions(
                (
                    CustomActionDef(name="alpha", default_keys=("a",)),
                    CustomActionDef(name="bravo", default_keys=("b",)),
                )
            )
            declared = wait_for_snapshot(
                listener, lambda snapshot: bool(snapshot.custom_actions.actions)
            )
            assert [action.name for action in declared.custom_actions.actions] == [
                "alpha",
                "bravo",
            ]

            assert listener.queue_custom_press(1, generation=generation)
            assert not listener.queue_custom_press(
                protocol.MAX_CUSTOM_ACTIONS, generation=generation
            )
            message = ControlMsg(
                car_index=0,
                controls=CarControls(throttle=1.0),
                buttons=protocol.ACTION_RESET,
                seq=7,
            )
            assert listener.send_controls(message, generation=generation)

            received = wait_until(session.latest_controls)
            assert received is not None
            assert received.car_index == 0
            assert received.controls.throttle == pytest.approx(1.0)
            assert received.seq == 7
            assert session.take_actions() == protocol.ACTION_RESET
            assert session.take_actions() == 0
            assert session.take_custom_actions() == ["bravo"]
            assert session.take_custom_actions() == []

            renderer = session.debug_renderer()
            assert renderer is not None
            with renderer.draw_group("expiring", lifetime=Lifetime.ticks(1)) as draw:
                draw.line((0.0, 0.0, 0.0), (10.0, 0.0, 0.0))
            with renderer.draw_group("persistent") as draw:
                draw.point((0.0, 0.0, 0.0))

            arena.step(1)
            wait_for_snapshot(
                listener,
                lambda snapshot: (
                    {"expiring", "persistent"} <= set(snapshot.debug.group_names())
                ),
            )

            arena.step(2)
            expired = wait_for_snapshot(
                listener,
                lambda snapshot: (
                    "expiring" not in set(snapshot.debug.group_names())
                    and "persistent" in set(snapshot.debug.group_names())
                ),
            )
            assert expired.debug_transfers >= 2

            with renderer.draw_group("editable") as draw:
                draw.line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
                draw.line((0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
            item = renderer.item("editable", 0)
            with renderer.draw_group("editable") as draw:
                draw.line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
                draw.line((0.0, 0.0, 0.0), (0.0, 2.0, 0.0))
            with pytest.raises(DebugStaleHandleError):
                item.remove()
            assert renderer.clear_group("missing") is False
            assert renderer.remove_mesh("missing") is False

            session.close()
            wait_for_snapshot(
                listener,
                lambda snapshot: (
                    snapshot.status == "waiting" and snapshot.generation > generation
                ),
            )
            assert not session.connected
            assert session.latest_controls() is None
            assert not listener.send_controls(message, generation=generation)
            assert not listener.queue_custom_press(0, generation=generation)
