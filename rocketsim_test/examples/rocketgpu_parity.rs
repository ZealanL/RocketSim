// RocketSim candidate generator for the RocketGPU output-parity harness.
//
// This example reads the same binary scenario file as the C++ reference,
// applies the public v3 car state and ball state to a RocketSim arena, steps
// the arena, and writes a text trace of raw f32/u32/u64 bits.
//
// It uses only the Rust `rocketsim` public API. It does not need the C++
// reference or the optional `v2` feature.
//
// Usage:
//   rocketgpu_parity --scenario FILE --trace FILE --mesh-dir DIR
//       [--match-reference-goal-order | --local-frames FILE]

use std::{
    env,
    error::Error,
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

use rocketsim::{
    Arena, ArenaConfig, BallRotationMode, BallState, CarBodyConfig, CarControls, CarCore, CarState,
    CarTuning, GameMode, Mat3A, PhysState, Team, Vec3A,
};

#[path = "rocketgpu_parity/local_frames.rs"]
mod local_frames;

const SCHEMA: &str = "\
# RGPARITY-TRACE 1
schema ball pos.x f32
schema ball pos.y f32
schema ball pos.z f32
schema ball rot.f.x f32
schema ball rot.f.y f32
schema ball rot.f.z f32
schema ball rot.r.x f32
schema ball rot.r.y f32
schema ball rot.r.z f32
schema ball rot.u.x f32
schema ball rot.u.y f32
schema ball rot.u.z f32
schema ball vel.x f32
schema ball vel.y f32
schema ball vel.z f32
schema ball ang_vel.x f32
schema ball ang_vel.y f32
schema ball ang_vel.z f32
schema car pos.x f32
schema car pos.y f32
schema car pos.z f32
schema car rot.f.x f32
schema car rot.f.y f32
schema car rot.f.z f32
schema car rot.r.x f32
schema car rot.r.y f32
schema car rot.r.z f32
schema car rot.u.x f32
schema car rot.u.y f32
schema car rot.u.z f32
schema car vel.x f32
schema car vel.y f32
schema car vel.z f32
schema car ang_vel.x f32
schema car ang_vel.y f32
schema car ang_vel.z f32
schema car controls.throttle f32
schema car controls.steer f32
schema car controls.pitch f32
schema car controls.yaw f32
schema car controls.roll f32
schema car controls.jump bool
schema car controls.boost bool
schema car controls.handbrake bool
schema car has_jumped bool
schema car has_double_jumped bool
schema car has_flipped bool
schema car flip_rel_torque.x f32
schema car flip_rel_torque.y f32
schema car flip_rel_torque.z f32
schema car jump_ticks u32
schema car flip_time f32
schema car is_flipping bool
schema car is_jumping bool
schema car jump_hold_broken bool
schema car air_time f32
schema car air_time_since_jump f32
schema car boost f32
schema car handbrake_val f32
schema car is_supersonic bool
schema car supersonic_grace_timer f32
schema car time_since_boosted f32
schema car boosting_time f32
schema car is_boosting bool
schema car is_auto_flipping bool
schema car auto_flip_timer f32
schema car auto_flip_torque_scale f32
schema car bump_cooldown_timer f32
schema car bump_cooldown_victim u32
schema car last_extra_hit_tick u64
schema car is_demoed bool
schema car demo_respawn_timer f32
schema car is_on_ground bool
schema car wheel0_contact bool
schema car wheel1_contact bool
schema car wheel2_contact bool
schema car wheel3_contact bool
schema car has_world_contact bool
schema car world_contact_normal.x f32
schema car world_contact_normal.y f32
schema car world_contact_normal.z f32
schema car prev_controls.throttle f32
schema car prev_controls.steer f32
schema car prev_controls.pitch f32
schema car prev_controls.yaw f32
schema car prev_controls.roll f32
schema car prev_controls.jump bool
schema car prev_controls.boost bool
schema car prev_controls.handbrake bool
end_schema
";

const MAGIC: u32 = 0x3150_4752; // "RGP1"
// Version 2 is the original format for Soccar (0) and TheVoid (1).
// Version 3 keeps the same layout and adds Heatseeker (2) and Snowday (3).
const BASE_VERSION: u32 = 2;
const MODE_VERSION: u32 = 3;

struct Reader {
    data: Vec<u8>,
    pos: usize,
}

impl Reader {
    fn new(path: &str) -> Result<Self, String> {
        let data = std::fs::read(path).map_err(|e| format!("cannot read {path}: {e}"))?;
        Ok(Self { data, pos: 0 })
    }

    fn take(&mut self, count: usize) -> Result<&[u8], String> {
        let end = self
            .pos
            .checked_add(count)
            .ok_or("scenario offset overflow")?;
        if end > self.data.len() {
            return Err("scenario file is truncated".into());
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn u32(&mut self) -> Result<u32, String> {
        let bytes = self.take(4)?;
        Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    fn u64(&mut self) -> Result<u64, String> {
        let lo = u64::from(self.u32()?);
        let hi = u64::from(self.u32()?);
        Ok(lo | (hi << 32))
    }

    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_bits(self.u32()?))
    }

    fn controls(&mut self) -> Result<CarControls, String> {
        Ok(CarControls {
            throttle: self.f32()?,
            steer: self.f32()?,
            pitch: self.f32()?,
            yaw: self.f32()?,
            roll: self.f32()?,
            jump: self.u32()? != 0,
            boost: self.u32()? != 0,
            handbrake: self.u32()? != 0,
        })
    }

    fn at_end(&self) -> bool {
        self.pos == self.data.len()
    }
}

struct BallInput {
    pos: Vec3A,
    rot: Mat3A,
    vel: Vec3A,
    ang_vel: Vec3A,
}

struct CarInput {
    index: usize,
    team: Team,
    body: u32,
    state: CarStateInput,
}

struct CarStateInput {
    pos: Vec3A,
    rot: Mat3A,
    vel: Vec3A,
    ang_vel: Vec3A,
    controls: CarControls,
    has_jumped: bool,
    has_double_jumped: bool,
    has_flipped: bool,
    flip_rel_torque: Vec3A,
    jump_ticks: u32,
    flip_time: f32,
    is_flipping: bool,
    is_jumping: bool,
    jump_hold_broken: bool,
    air_time: f32,
    air_time_since_jump: f32,
    boost: f32,
    handbrake_val: f32,
    is_supersonic: bool,
    supersonic_grace_timer: f32,
    time_since_boosted: f32,
    boosting_time: f32,
    is_boosting: bool,
    is_auto_flipping: bool,
    auto_flip_timer: f32,
    auto_flip_torque_scale: f32,
    bump_cooldown_timer: f32,
    bump_cooldown_victim: Option<usize>,
    last_extra_hit_tick: Option<u64>,
    has_last_extra_hit_tick: bool,
    is_demoed: bool,
    demo_respawn_timer: f32,
    is_on_ground: bool,
    wheels_with_contact: [bool; 4],
    has_world_contact: bool,
    world_contact_normal: Vec3A,
    prev_controls: CarControls,
    has_prev_controls: bool,
}

struct Scenario {
    mode: GameMode,
    ticks: u32,
    no_ball_rot: bool,
    seed: u64,
    ball: BallInput,
    cars: Vec<CarInput>,
    controls: Vec<CarControls>,
}

fn read_vec3(reader: &mut Reader) -> Result<Vec3A, String> {
    Ok(Vec3A::new(reader.f32()?, reader.f32()?, reader.f32()?))
}

fn read_mat3(reader: &mut Reader) -> Result<Mat3A, String> {
    Ok(Mat3A::from_cols(
        read_vec3(reader)?,
        read_vec3(reader)?,
        read_vec3(reader)?,
    ))
}

fn read_scenario(path: &str) -> Result<Scenario, String> {
    let mut reader = Reader::new(path)?;

    let magic = reader.u32()?;
    let version = reader.u32()?;
    if magic != MAGIC {
        return Err("unsupported scenario file header".into());
    }
    if version != BASE_VERSION && version != MODE_VERSION {
        return Err(format!("unsupported scenario file version {version}"));
    }

    let _scenario_id = reader.u32()?;
    let mode_code = reader.u32()?;
    let mode = match mode_code {
        0 => GameMode::Soccar,
        1 => GameMode::TheVoid,
        2 if version >= MODE_VERSION => GameMode::Heatseeker,
        3 if version >= MODE_VERSION => GameMode::Snowday,
        2 | 3 => {
            return Err(format!(
                "game mode {mode_code} needs scenario version {MODE_VERSION}"
            ));
        }
        other => return Err(format!("unsupported game mode {other}")),
    };
    let ticks = reader.u32()?;
    let no_ball_rot = reader.u32()? != 0;
    let _tick_rate = reader.f32()?;
    let seed = reader.u64()?;

    let car_count = reader.u32()? as usize;
    let control_count = reader.u32()? as usize;

    let ball = BallInput {
        pos: read_vec3(&mut reader)?,
        rot: read_mat3(&mut reader)?,
        vel: read_vec3(&mut reader)?,
        ang_vel: read_vec3(&mut reader)?,
    };

    let mut cars = Vec::with_capacity(car_count);
    for _ in 0..car_count {
        let index = reader.u32()? as usize;
        let team = match reader.u32()? {
            0 => Team::Blue,
            1 => Team::Orange,
            other => return Err(format!("unsupported team {other}")),
        };
        let body = reader.u32()?;
        if body > 6 {
            return Err(format!("unsupported body {body}"));
        }

        let state = CarStateInput {
            pos: read_vec3(&mut reader)?,
            rot: read_mat3(&mut reader)?,
            vel: read_vec3(&mut reader)?,
            ang_vel: read_vec3(&mut reader)?,
            controls: reader.controls()?,
            has_jumped: reader.u32()? != 0,
            has_double_jumped: reader.u32()? != 0,
            has_flipped: reader.u32()? != 0,
            flip_rel_torque: read_vec3(&mut reader)?,
            jump_ticks: reader.u32()?,
            flip_time: reader.f32()?,
            is_flipping: reader.u32()? != 0,
            is_jumping: reader.u32()? != 0,
            jump_hold_broken: reader.u32()? != 0,
            air_time: reader.f32()?,
            air_time_since_jump: reader.f32()?,
            boost: reader.f32()?,
            handbrake_val: reader.f32()?,
            is_supersonic: reader.u32()? != 0,
            supersonic_grace_timer: reader.f32()?,
            time_since_boosted: reader.f32()?,
            boosting_time: reader.f32()?,
            is_boosting: reader.u32()? != 0,
            is_auto_flipping: reader.u32()? != 0,
            auto_flip_timer: reader.f32()?,
            auto_flip_torque_scale: reader.f32()?,
            bump_cooldown_timer: reader.f32()?,
            bump_cooldown_victim: {
                let victim = reader.u32()?;
                if victim == 0 {
                    None
                } else {
                    Some((victim - 1) as usize)
                }
            },
            last_extra_hit_tick: {
                let tick = reader.u64()?;
                if tick == u64::MAX { None } else { Some(tick) }
            },
            has_last_extra_hit_tick: reader.u32()? != 0,
            is_demoed: reader.u32()? != 0,
            demo_respawn_timer: reader.f32()?,
            is_on_ground: reader.u32()? != 0,
            wheels_with_contact: [
                reader.u32()? != 0,
                reader.u32()? != 0,
                reader.u32()? != 0,
                reader.u32()? != 0,
            ],
            has_world_contact: reader.u32()? != 0,
            world_contact_normal: read_vec3(&mut reader)?,
            has_prev_controls: reader.u32()? != 0,
            prev_controls: reader.controls()?,
        };

        cars.push(CarInput {
            index,
            team,
            body,
            state,
        });
    }

    if control_count != ticks as usize * car_count {
        return Err("scenario control count does not match ticks * cars".into());
    }
    let mut controls = Vec::with_capacity(control_count);
    for _ in 0..control_count {
        controls.push(reader.controls()?);
    }

    if !reader.at_end() {
        return Err("scenario file has trailing bytes".into());
    }

    Ok(Scenario {
        mode,
        ticks,
        no_ball_rot,
        seed,
        ball,
        cars,
        controls,
    })
}

fn car_body_config(body: u32) -> Result<CarBodyConfig, String> {
    match body {
        0 => Ok(CarBodyConfig::OCTANE),
        1 => Ok(CarBodyConfig::DOMINUS),
        2 => Ok(CarBodyConfig::PLANK),
        3 => Ok(CarBodyConfig::BREAKOUT),
        4 => Ok(CarBodyConfig::HYBRID),
        5 => Ok(CarBodyConfig::MERC),
        6 => Ok(CarBodyConfig::PSYCLOPS),
        other => Err(format!("unsupported car body preset {other}")),
    }
}

fn apply_car_state(arena: &mut Arena, index: usize, input: &CarStateInput) -> Result<(), String> {
    if input.has_world_contact || input.world_contact_normal != Vec3A::ZERO {
        return Err(
            "the Rust public API cannot seed a world-contact normal; scenario must not set one"
                .into(),
        );
    }
    if !input.has_last_extra_hit_tick && input.last_extra_hit_tick.is_some() {
        return Err("has_last_extra_hit_tick must be set when last_extra_hit_tick is set".into());
    }

    let jump_starts = input.is_jumping && input.jump_ticks == 0 && input.controls.jump;
    let flip_starts = input.is_flipping && input.flip_time == 0.0 && input.controls.jump;

    // Mirror RocketGPU SetStateV3's v3 import normalization so both sides
    // receive the same simulated state from the same public v3 input.
    let core = CarCore {
        phys: PhysState {
            pos: input.pos,
            rot_mat: input.rot,
            vel: input.vel,
            ang_vel: input.ang_vel,
        },
        controls: input.controls,
        has_jumped: input.has_jumped && !jump_starts,
        has_double_jumped: input.has_double_jumped && !flip_starts,
        has_flipped: input.has_flipped && !flip_starts,
        flip_rel_torque: input.flip_rel_torque,
        jump_ticks: input.jump_ticks,
        flip_time: input.flip_time,
        is_flipping: input.is_flipping && !flip_starts,
        is_jumping: input.is_jumping && !jump_starts,
        jump_hold_broken: input.jump_hold_broken,
        air_time_since_jump: input.air_time_since_jump,
        boost: input.boost,
        is_auto_flipping: input.is_auto_flipping,
        auto_flip_timer: input.auto_flip_timer,
        auto_flip_torque_scale: input.auto_flip_torque_scale,
        bump_cooldown_timer: input.bump_cooldown_timer,
        bump_cooldown_victim: input.bump_cooldown_victim,
        last_extra_hit_tick: input.last_extra_hit_tick,
        is_demoed: input.is_demoed,
        demo_respawn_timer: input.demo_respawn_timer,
    };

    let mut state: CarState = CarState::from(core).with_tuning(CarTuning {
        handbrake_val: input.handbrake_val,
        is_supersonic: input.is_supersonic,
        supersonic_grace_timer: input.supersonic_grace_timer,
        time_since_boosted: input.time_since_boosted,
        boosting_time: input.boosting_time,
        is_boosting: input.is_boosting,
        air_time: input.air_time,
    });
    state.set_contact_flags(input.is_on_ground, input.wheels_with_contact);

    if input.has_prev_controls {
        state.set_prev_controls(input.prev_controls);
    } else {
        let mut prev = input.controls;
        if jump_starts || flip_starts {
            prev.jump = false;
        }
        state.set_prev_controls(prev);
    }

    arena.seed_car_state(index, state);
    Ok(())
}

// An absent history field asks the compatibility layer to infer a prior hit
// from the imported car and ball. An explicit empty history does not.
fn overlapping_and_separating(
    car: &CarStateInput,
    config: CarBodyConfig,
    ball: &BallState,
    ball_radius: f32,
) -> bool {
    let axes = [car.rot.x_axis, car.rot.y_axis, car.rot.z_axis];
    let mut center = car.pos;
    for (axis, offset) in axes.into_iter().zip(config.hitbox_pos_offset().to_array()) {
        center += axis * offset;
    }

    let delta = ball.pos - center;
    let mut normal = delta;
    for (axis, half_size) in axes
        .into_iter()
        .zip((config.hitbox_size() * 0.5).to_array())
    {
        let projection = axis.dot(delta);
        let outside = projection - projection.clamp(-half_size, half_size);
        normal -= axis * (projection - outside);
    }

    let distance = normal.length();
    distance > 0.0 && distance - ball_radius <= 2.0 && (ball.vel - car.vel).dot(normal) > 0.0
}

fn push_f32(items: &mut Vec<String>, value: f32) {
    items.push(format!("0x{:08x}", value.to_bits()));
}

fn push_bool(items: &mut Vec<String>, value: bool) {
    items.push(if value {
        "0x00000001".to_string()
    } else {
        "0x00000000".to_string()
    });
}

fn push_u32(items: &mut Vec<String>, value: u32) {
    items.push(format!("0x{value:08x}"));
}

fn push_u64(items: &mut Vec<String>, value: u64) {
    items.push(format!("0x{value:016x}"));
}

fn push_controls(items: &mut Vec<String>, controls: &CarControls) {
    push_f32(items, controls.throttle);
    push_f32(items, controls.steer);
    push_f32(items, controls.pitch);
    push_f32(items, controls.yaw);
    push_f32(items, controls.roll);
    push_bool(items, controls.jump);
    push_bool(items, controls.boost);
    push_bool(items, controls.handbrake);
}

fn write_ball_record<W: Write>(out: &mut W, tick: u32, state: &BallState) -> std::io::Result<()> {
    let mut items = Vec::with_capacity(18);
    push_vec3(&mut items, state.phys.pos);
    push_mat3(&mut items, state.phys.rot_mat);
    push_vec3(&mut items, state.phys.vel);
    push_vec3(&mut items, state.phys.ang_vel);
    write_record_io(out, tick, "ball", -1, &items)
}

fn push_vec3(items: &mut Vec<String>, value: Vec3A) {
    push_f32(items, value.x);
    push_f32(items, value.y);
    push_f32(items, value.z);
}

fn push_mat3(items: &mut Vec<String>, value: Mat3A) {
    push_vec3(items, value.x_axis);
    push_vec3(items, value.y_axis);
    push_vec3(items, value.z_axis);
}

fn write_car_record<W: Write>(
    out: &mut W,
    tick: u32,
    index: usize,
    state: &CarState,
) -> std::io::Result<()> {
    let mut items = Vec::with_capacity(71);
    push_vec3(&mut items, state.phys.pos);
    push_mat3(&mut items, state.phys.rot_mat);
    push_vec3(&mut items, state.phys.vel);
    push_vec3(&mut items, state.phys.ang_vel);
    push_controls(&mut items, &state.controls);
    push_bool(&mut items, state.has_jumped);
    push_bool(&mut items, state.has_double_jumped);
    push_bool(&mut items, state.has_flipped);
    push_vec3(&mut items, state.flip_rel_torque);
    push_u32(&mut items, state.jump_ticks);
    push_f32(&mut items, state.flip_time);
    push_bool(&mut items, state.is_flipping);
    push_bool(&mut items, state.is_jumping);
    push_bool(&mut items, state.jump_hold_broken);
    push_f32(&mut items, state.air_time);
    push_f32(&mut items, state.air_time_since_jump);
    push_f32(&mut items, state.boost);
    push_f32(&mut items, state.handbrake_val);
    push_bool(&mut items, state.is_supersonic);
    push_f32(&mut items, state.supersonic_grace_timer);
    push_f32(&mut items, state.time_since_boosted);
    push_f32(&mut items, state.boosting_time);
    push_bool(&mut items, state.is_boosting);
    push_bool(&mut items, state.is_auto_flipping);
    push_f32(&mut items, state.auto_flip_timer);
    push_f32(&mut items, state.auto_flip_torque_scale);
    push_f32(&mut items, state.bump_cooldown_timer);
    push_u32(
        &mut items,
        state
            .bump_cooldown_victim
            .map_or(0, |victim| (victim as u32) + 1),
    );
    push_u64(&mut items, state.last_extra_hit_tick.unwrap_or(u64::MAX));
    push_bool(&mut items, state.is_demoed);
    push_f32(&mut items, state.demo_respawn_timer);
    push_bool(&mut items, state.is_on_ground());
    for wheel in state.wheels_with_contact() {
        push_bool(&mut items, wheel.is_some());
    }
    let current_world_contact_normal = state.world_contact_normal();
    push_bool(&mut items, current_world_contact_normal.is_some());
    push_vec3(
        &mut items,
        current_world_contact_normal
            .or(state.last_world_contact_normal())
            .unwrap_or(Vec3A::ZERO),
    );
    push_controls(&mut items, state.prev_controls());
    write_record_io(out, tick, "car", index as i32, &items)
}

fn write_record_io<W: Write>(
    out: &mut W,
    tick: u32,
    entity: &str,
    index: i32,
    items: &[String],
) -> std::io::Result<()> {
    write!(out, "record {tick} {entity} {index}")?;
    for item in items {
        write!(out, " {item}")?;
    }
    writeln!(out)
}

fn run() -> Result<(), Box<dyn Error>> {
    let mut scenario_path = None;
    let mut trace_path = None;
    let mut mesh_dir = String::new();
    let mut local_frames = None;
    let mut match_reference_goal_order = false;

    let args: Vec<String> = env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--scenario" if i + 1 < args.len() => {
                scenario_path = Some(args[i + 1].clone());
                i += 2;
            }
            "--trace" if i + 1 < args.len() => {
                trace_path = Some(args[i + 1].clone());
                i += 2;
            }
            "--mesh-dir" if i + 1 < args.len() => {
                mesh_dir = args[i + 1].clone();
                i += 2;
            }
            "--local-frames" if i + 1 < args.len() && local_frames.is_none() => {
                local_frames = Some(Path::new(&args[i + 1]));
                i += 2;
            }
            "--match-reference-goal-order" => {
                match_reference_goal_order = true;
                i += 1;
            }
            other => return Err(format!("unknown or incomplete argument: {other}").into()),
        }
    }

    let scenario_path = scenario_path.ok_or("missing --scenario")?;
    let trace_path = trace_path.ok_or("missing --trace")?;
    let scenario = read_scenario(&scenario_path)?;

    if scenario.cars.iter().any(|car| car.state.has_world_contact) {
        return Err(
            "scenario sets a world-contact normal, which the Rust public API cannot seed".into(),
        );
    }

    if local_frames.is_some() && match_reference_goal_order {
        return Err("choose either local frames or matching goal order".into());
    }

    if scenario.mode != GameMode::TheVoid {
        if mesh_dir.is_empty() {
            return Err("Soccar scenarios need --mesh-dir".into());
        }
        if (local_frames.is_some() || match_reference_goal_order)
            && !scenario.mode.has_soccar_arena()
        {
            return Err(
                "local frame overrides only support Soccar, Heatseeker, and Snowday scenarios"
                    .into(),
            );
        }
        let mesh_dir = Path::new(&mesh_dir);
        if let Some(path) = local_frames {
            local_frames::init(mesh_dir, path)?;
        } else if match_reference_goal_order {
            local_frames::init_reference_goal_order(mesh_dir)?;
        } else {
            rocketsim::init(mesh_dir, true)?;
        }
    }

    let config = ArenaConfig::new(scenario.mode)
        .with_ball_rotation(if scenario.no_ball_rot {
            BallRotationMode::Locked
        } else {
            BallRotationMode::Simulated
        })
        .with_rng_seed(scenario.seed);
    let mut arena = Arena::new_with_config(config);

    for car in &scenario.cars {
        let idx = arena.add_car(car.team, car_body_config(car.body)?);
        if idx != car.index {
            return Err(format!("car index mismatch: scenario {} arena {}", car.index, idx).into());
        }
    }

    let mut ball = BallState::DEFAULT;
    ball.phys = PhysState {
        pos: scenario.ball.pos,
        rot_mat: scenario.ball.rot,
        vel: scenario.ball.vel,
        ang_vel: scenario.ball.ang_vel,
    };
    ball.wake();
    arena.set_ball_state(ball);

    for car in &scenario.cars {
        apply_car_state(&mut arena, car.index, &car.state)?;
    }

    let file = File::create(&trace_path)?;
    let mut out = BufWriter::new(file);
    out.write_all(SCHEMA.as_bytes())?;

    write_ball_record(&mut out, 0, arena.get_ball_state())?;
    for (idx, _) in scenario.cars.iter().enumerate() {
        write_car_record(&mut out, 0, idx, arena.get_car_state(idx))?;
    }

    let ball = *arena.get_ball_state();
    let ball_radius = arena.mutator_config().ball_radius;
    for car in &scenario.cars {
        let state = &car.state;
        let previous = state.last_extra_hit_tick == Some(arena.tick_count())
            || (!state.has_last_extra_hit_tick
                && overlapping_and_separating(
                    state,
                    car_body_config(car.body)?,
                    &ball,
                    ball_radius,
                ));
        if previous {
            arena.seed_car_previous_extra_hit(car.index);
        }
    }

    let car_count = scenario.cars.len();
    for tick in 0..scenario.ticks {
        for idx in 0..car_count {
            arena.set_car_controls(idx, scenario.controls[tick as usize * car_count + idx]);
        }
        arena.step_tick();

        write_ball_record(&mut out, tick + 1, arena.get_ball_state())?;
        for idx in 0..car_count {
            write_car_record(&mut out, tick + 1, idx, arena.get_car_state(idx))?;
        }
    }

    out.flush()?;
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("rust parity error: {error}");
        std::process::exit(1);
    }
}
