# rlbot-rocketsim

Convert between RLBot v5 packets and RocketSim state. This crate uses
RocketSim 0.4 from the same workspace. The core `rocketsim` crate does not
depend on this adapter or the RLBot client. The adapter supports standard
Soccar, Hoops, Dropshot, Snowday, and Heatseeker matches without mutators.

## Enrich an incoming packet

Initialize RocketSim, create a match context from RLBot's static match data, and
update the enricher with each game packet:

```rust
use rlbot_rocketsim::{GameStateEnricher, MatchContext};
use rlbot_rocketsim::rocketsim::init_from_default;

init_from_default(true)?;

let context = MatchContext::new(&match_configuration, &field_info)?;
let mut enricher = GameStateEnricher::from_match_context(context);

let players = enricher.update(&game_packet)?;
// `player_index` is the latest GamePacket.players slot. Use
// `car_state_by_player_id` when retaining participant identity across packets.
let car = enricher.car_state(players[0].player_index).unwrap();
let ball = enricher.ball_state();
```

`GameStateEnricher` keeps a persistent RocketSim arena. RLBot remains authoritative
for packet data such as physics, controls, boost, and jump state, while RocketSim
supplies wheel contacts, contact normals, and other simulation history.
Adding or removing a participant does not reset the remaining participants'
history. A packet slot or arena index can change. Use the participant ID to
track a car across packets.

For Hoops, set `MatchConfiguration.game_mode` to `GameMode::Hoops` and load
RocketSim's Hoops collision meshes before you create the enricher. RocketSim
provides the arena geometry and scoring rules. The adapter uses the boost pads
in `FieldInfo`. If the list is empty, it uses RocketSim's 20 Hoops pads.
The adapter accepts the RocketSim collision diameter (about 192.77 uu) and the
[RLBot guide's nominal diameter](https://wiki.rlbot.org/v5/botmaking/hoops/#ball)
(196.76 uu). Both use the same RocketSim collision geometry.

For Dropshot, set `MatchConfiguration.game_mode` to `GameMode::Dropshot` and
load the Dropshot collision meshes. RocketSim supplies the standard 140-tile
arena and boost recharge. Dropshot has no boost pads. The adapter accepts the
RocketSim collision diameter (about 200.51 uu) and the
[RLBot guide's nominal diameter](https://wiki.rlbot.org/v5/botmaking/dropshot/#ball)
(204.48 uu).

When a Dropshot packet supplies tile damage, it must describe all 140 tiles.
The adapter uses these states to update floor collision. Read them with
`enricher.arena().get_tile_states()`.
The adapter converts RLBot charge levels `0..=2` to RocketSim levels `1..=3`.
It uses the latest touch and observed tile damage to estimate which side can
take damage.

For Snowday, set `MatchConfiguration.game_mode` to `GameMode::Snowday` and
load the Soccar collision meshes. Snowday uses the Soccar boost pads unless
`FieldInfo` supplies a layout. The RocketSim puck is 228.5 uu in diameter and
62.5 uu high. The adapter checks both packet dimensions. During `Inactive`,
`Countdown`, or `Kickoff`, it also accepts the default Soccar sphere that
RLBot can report as a placeholder. The arena still uses the puck.

For Heatseeker, set `MatchConfiguration.game_mode` to `GameMode::Heatseeker`
and load the Soccar collision meshes. RocketSim uses the Soccar pad layout by
default and supplies infinite boost. The adapter imports RLBot's target speed.
It infers the target goal from new touches and observed back-wall rebounds.
The kickoff serve does not home until a car touches the ball.

## Export a car to RLBot

- Use `CarInfoExt` or `ArenaExt` for a stateless conversion. A finite
  `dodge_timeout` assumes no jump hold and is a lower bound. An unknown hold
  can also cause the converter to return `-1`.
- Use `car_to_player_info_with_history` with `CarConversionHistory` to preserve
  the known jump-hold extension and active double-jump state. Both of these
  paths keep the state's boost and demo timer. Use them for enriched packets.
- For a car that RocketSim simulates, keep one `rocketsim::rlbot::v5::CarObserver`
  per car. After each tick, call `observer.update(state, arena.mutator_config())`.
  Pass `observer.read()` and the same tick's state to
  `car_to_player_info_with_observation`. Use this path for the observed boost
  and demo timeout. It does not quantize the pose or recover missing jump
  history.

On the last demo tick the observer reports the car back, but the arena has not
spawned its new body. The observation export returns `RespawnPhysicsUnavailable`
instead of emitting the old pose as a live car. Export again on the next tick.

## Examples

```sh
cargo run --locked -p rlbot-rocketsim --example offline_enrichment
cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- hoops
cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- dropshot
cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- snowday
cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- heatseeker
cargo run --locked -p rlbot-rocketsim --example rocketsim_to_rlbot
cargo run --locked -p rlbot-rocketsim --example rlbot_to_rocketsim
```

Run these commands from the RocketSim workspace root. Use the workspace's
[`collision_meshes/` directory](../README.md#prepare-the-collision-meshes).

- `offline_enrichment`: synthetic packets for each supported mode without a
  server. The example shows how to update the arena, read wheel contacts on the
  second frame, look up a car by `player_id`, and export a car with history.
- `rocketsim_to_rlbot`: export one locally simulated car with a `CarObserver`.
- `rlbot_to_rocketsim`: live bot against an RLBot server. Needs the server;
  start with `offline_enrichment` otherwise.

## Important limitations

- RocketSim supports one ball. Context-backed enrichment rejects packets with
  zero or multiple balls.
- Hoops and Dropshot packets contain ball motion but no kickoff launch timer.
  The adapter imports the launch when RLBot reports it. A prediction from a
  packet before the launch does not schedule its own launch.
- A Dropshot packet can omit tiles or report `-1` for charge. In that case,
  the adapter keeps RocketSim's estimate. A new arena starts with undamaged
  tiles. The adapter cannot recover damage from missed frames or the exact
  force within a charge level.
- RLBot does not send the Heatseeker target goal or the speedup timer. The
  adapter estimates both from packet history. If you join during play, it
  needs a touch on the ball to infer the target and may miss earlier rebounds.
- RLBot `AirState` is not wheel-contact data. Ground and wheel contacts are
  calculated by RocketSim from the car's physics.
- RLBot's `dodge_timeout` cannot be converted exactly into RocketSim's
  `air_time_since_jump`; the two timers measure different intervals.
- Some state exists in only one API and therefore cannot be round-tripped.
- `car_state`, `car_conversion_history`, and `initial_jump_duration` use the
  latest `GamePacket.players` slot. Use their `*_by_player_id` counterparts for
  stable participant identity across packet reordering.

## Source and validation

The adapter came from the [standalone `rlbot-rocketsim` repository](https://github.com/VirxEC/rlbot-rocketsim/tree/8f3584cec4be9ae787570d3a02c47c03083234fe)
with the RocketSim 0.4 conversion changes. This workspace is the source for
further changes. The package name stays `rlbot-rocketsim`. Starting with
0.4.0, its version matches `rocketsim`.

```sh
cargo test --locked -p rlbot-rocketsim --all-targets
cargo test --locked -p rlbot-rocketsim --doc
```
