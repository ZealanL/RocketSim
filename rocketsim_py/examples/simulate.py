"""Run a mesh-free RocketSim arena and match its first ball hit.

Run this file from the repository root after the package is built:

    uv run --no-project python rocketsim_py/examples/simulate.py

The example uses ``GameMode.THE_VOID``. It needs no collision meshes.
"""

from rocketsim import (
    Arena,
    BallState,
    CarControls,
    CarCore,
    CarHitBall,
    GameMode,
    PhysState,
    Team,
    Vec3,
)


def main() -> None:
    arena = Arena(GameMode.THE_VOID, seed=7)
    car_idx = arena.add_car(Team.BLUE)

    # Put the car and the ball at one point. The first tick emits CarHitBall.
    point = Vec3(0.0, 0.0, 100.0)
    arena.place_car(car_idx, CarCore.aerial(PhysState(pos=point)))
    arena.set_ball_state(BallState(phys=PhysState(pos=point)))
    arena.wake_ball()

    events = arena.step()
    hits = 0
    for event in events:
        match event:
            case CarHitBall(car_index=hit_car):
                hits += 1
                print(f"tick {event.tick}: car {hit_car} hit the ball")
            case _:
                pass

    if hits == 0:
        raise RuntimeError("the first tick did not report CarHitBall")

    # Controls remain active until you replace them.
    arena.set_car_controls(
        car_idx,
        CarControls(throttle=1.0, steer=0.25, boost=True),
    )
    arena.advance(4)
    arena.set_car_controls(car_idx, CarControls.DEFAULT)

    car = arena.car_state(car_idx)
    print(f"tick {arena.tick_count}: car position {car.position}")
    print(f"snapshot cars: {arena.snapshot().num_cars}")


if __name__ == "__main__":
    main()
