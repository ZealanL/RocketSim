//! Live RLBot bot that enriches every packet with RocketSim contacts.
//!
//! Needs a running RLBot server (see the `rlbot` crate docs for setup):
//!
//! ```sh
//! cargo run --locked -p rlbot-rocketsim --example rlbot_to_rocketsim
//! ```
//!
//! For an offline walkthrough without a server, see
//! `examples/offline_enrichment.rs` instead. The pattern is the same:
//! build a [`MatchContext`](rlbot_rocketsim::MatchContext) once from the
//! match configuration, wrap it in a
//! [`GameStateEnricher`](rlbot_rocketsim::GameStateEnricher), then call
//! `update` per `GamePacket` and read cars by stable `player_id`.

use std::sync::Arc;

use rlbot_rocketsim::{
    GameStateEnricher, MatchContext,
    rlbot::{
        RLBotConnection,
        agents::{BotAgent, run_bot_agents},
        flat::{
            ControllableInfo, ControllerState, FieldInfo, GamePacket, MatchConfiguration,
            PlayerInput,
        },
        util::{AgentEnvironment, PacketQueue},
    },
    rocketsim::init_from_default,
};

struct RocketSimAgent {
    player_id: i32,
    input_index: u32,
    enricher: GameStateEnricher,
}

impl BotAgent for RocketSimAgent {
    fn new(
        _team: u32,
        controllable_info: ControllableInfo,
        match_config: Arc<MatchConfiguration>,
        field_info: Arc<FieldInfo>,
        _packet_queue: &mut PacketQueue,
    ) -> Self {
        init_from_default(true).expect("initialize RocketSim collision meshes");
        let context = MatchContext::new(&match_config, &field_info)
            .expect("build RocketSim match context from RLBot configuration");

        Self {
            player_id: match_config.player_configurations[controllable_info.index as usize]
                .player_id,
            input_index: controllable_info.index,
            enricher: GameStateEnricher::from_match_context(context),
        }
    }

    fn tick(&mut self, game_packet: &GamePacket, packet_queue: &mut PacketQueue) {
        if self.enricher.update(game_packet).is_err() {
            return;
        }
        let Some(_state) = self.enricher.car_state_by_player_id(self.player_id) else {
            return;
        };

        packet_queue.push(PlayerInput {
            player_index: self.input_index,
            controller_state: ControllerState::default(),
        });
    }
}

fn main() {
    let AgentEnvironment {
        server_addr,
        agent_id,
    } = AgentEnvironment::from_env();
    let agent_id = agent_id.unwrap_or_else(|| "rlbot-rocketsim/example".into());
    let connection = RLBotConnection::new(&server_addr).expect("connect to RLBot");

    run_bot_agents::<RocketSimAgent>(agent_id, true, true, connection)
        .expect("run RLBot RocketSim example");
}
