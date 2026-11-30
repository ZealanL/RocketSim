// RocketGPU CPU reference generator for the RocketSim output-parity harness.
//
// This program reads a binary scenario file, applies the same public v3 car
// state and ball state to a RocketGPU compat arena, steps the arena, and
// writes a text trace of raw f32/u32/u64 bits.
//
// It uses the RocketGPU MIT source at ROCKETGPU_SOURCE_DIR. It is built by
// tools/rocketgpu-parity/CMakeLists.txt into target/rocketgpu-parity/.
// Fixture builds use the strict portable scalar CPU profile. The optional
// --native-sse-math flag selects a comparison path, not a fixture path.

#include <rocketgpu/rocketsim_compat.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

// A strict fixture build must not use a CPU path that can change the bits.
#if defined(ROCKETGPU_PARITY_STRICT_CPU) && \
    (defined(ROCKETGPU_CPU_ISPC) || defined(ROCKETGPU_USE_CUDA))
#error "rg_parity_reference: strict CPU profile has ISPC or CUDA enabled"
#endif

namespace {

using rocketgpu::CarConfig;
using rocketgpu::CarControls;
using rocketgpu::Team;
using rocketgpu::Vec3;
using rocketgpu::compat::Arena;
using rocketgpu::compat::ArenaConfig;
using rocketgpu::compat::BallStateCompat;
using rocketgpu::compat::Car;
using rocketgpu::compat::CarStateV3;
using rocketgpu::compat::GameMode;
using rocketgpu::compat::RotMat;

constexpr uint32_t kMagic = 0x31504752u;  // "RGP1"
// Version 2 is the original format for Soccar (0) and TheVoid (1).
// Version 3 keeps the same layout and adds Heatseeker (2) and Snowday (3).
constexpr uint32_t kBaseVersion = 2;
constexpr uint32_t kModeVersion = 3;

uint32_t FloatBits(float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

std::string Hex32(uint32_t value) {
    char buf[11];
    std::snprintf(buf, sizeof(buf), "0x%08x", value);
    return buf;
}

std::string Hex64(uint64_t value) {
    char buf[19];
    std::snprintf(buf, sizeof(buf), "0x%016llx", static_cast<unsigned long long>(value));
    return buf;
}

class Reader {
public:
    explicit Reader(const std::string& path) : file_(path, std::ios::binary) {
        if (!file_) {
            throw std::runtime_error("cannot open scenario file: " + path);
        }
    }

    uint32_t U32() {
        uint8_t b[4];
        ReadBytes(b, sizeof(b));
        return static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8) |
               (static_cast<uint32_t>(b[2]) << 16) | (static_cast<uint32_t>(b[3]) << 24);
    }

    uint64_t U64() {
        const uint64_t lo = U32();
        const uint64_t hi = U32();
        return lo | (hi << 32);
    }

    float F32() {
        const uint32_t bits = U32();
        float value = 0.0f;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    CarControls Controls() {
        CarControls controls;
        controls.throttle = F32();
        controls.steer = F32();
        controls.pitch = F32();
        controls.yaw = F32();
        controls.roll = F32();
        controls.jump = static_cast<uint8_t>(U32() != 0 ? 1 : 0);
        controls.boost = static_cast<uint8_t>(U32() != 0 ? 1 : 0);
        controls.handbrake = static_cast<uint8_t>(U32() != 0 ? 1 : 0);
        return controls;
    }

    bool AtEnd() {
        file_.peek();
        return file_.eof();
    }

private:
    void ReadBytes(void* dst, size_t count) {
        file_.read(static_cast<char*>(dst), static_cast<std::streamsize>(count));
        if (!file_) {
            throw std::runtime_error("scenario file is truncated");
        }
    }

    std::ifstream file_;
};

Vec3 ReadVec3(Reader& reader) {
    const float x = reader.F32();
    const float y = reader.F32();
    const float z = reader.F32();
    return Vec3(x, y, z);
}

CarConfig CarConfigForPreset(uint32_t body) {
    switch (body) {
        case 0:
            return rocketgpu::OctaneConfig();
        case 1:
            return rocketgpu::DominusConfig();
        case 2:
            return rocketgpu::PlankConfig();
        case 3:
            return rocketgpu::BreakoutConfig();
        case 4:
            return rocketgpu::HybridConfig();
        case 5:
            return rocketgpu::MercConfig();
        case 6:
            return rocketgpu::PsyclopsConfig();
        default:
            throw std::runtime_error("unsupported car body preset");
    }
}

struct CarInput {
    uint32_t index = 0;
    Team team = Team::Blue;
    uint32_t body = 0;
    CarStateV3 state;
};

struct Scenario {
    uint32_t scenario_id = 0;
    GameMode mode = GameMode::THE_VOID;
    uint32_t ticks = 0;
    bool no_ball_rot = true;
    float tick_rate = 120.0f;
    uint64_t seed = 0;
    BallStateCompat ball;
    std::vector<CarInput> cars;
    std::vector<CarControls> controls;  // tick-major, car-minor
};

Scenario ReadScenario(const std::string& path) {
    Reader reader(path);
    Scenario scenario;

    const uint32_t magic = reader.U32();
    const uint32_t version = reader.U32();
    if (magic != kMagic) {
        throw std::runtime_error("unsupported scenario file header");
    }
    if (version != kBaseVersion && version != kModeVersion) {
        throw std::runtime_error("unsupported scenario file version");
    }

    scenario.scenario_id = reader.U32();
    const uint32_t mode = reader.U32();
    switch (mode) {
        case 0:
            scenario.mode = GameMode::SOCCAR;
            break;
        case 1:
            scenario.mode = GameMode::THE_VOID;
            break;
        case 2:
            if (version < kModeVersion) {
                throw std::runtime_error("Heatseeker mode needs scenario version 3");
            }
            scenario.mode = GameMode::HEATSEEKER;
            break;
        case 3:
            if (version < kModeVersion) {
                throw std::runtime_error("Snowday mode needs scenario version 3");
            }
            scenario.mode = GameMode::SNOWDAY;
            break;
        default:
            throw std::runtime_error("unsupported game mode");
    }
    scenario.ticks = reader.U32();
    scenario.no_ball_rot = reader.U32() != 0;
    scenario.tick_rate = reader.F32();
    scenario.seed = reader.U64();

    const uint32_t car_count = reader.U32();
    const uint32_t control_count = reader.U32();

    scenario.ball.pos = ReadVec3(reader);
    scenario.ball.rotMat.forward = ReadVec3(reader);
    scenario.ball.rotMat.right = ReadVec3(reader);
    scenario.ball.rotMat.up = ReadVec3(reader);
    scenario.ball.vel = ReadVec3(reader);
    scenario.ball.angVel = ReadVec3(reader);
    scenario.ball.tickCountSinceUpdate = 0;

    scenario.cars.reserve(car_count);
    for (uint32_t i = 0; i < car_count; ++i) {
        CarInput car;
        car.index = reader.U32();
        car.team = reader.U32() == 0 ? Team::Blue : Team::Orange;
        car.body = reader.U32();
        if (car.body > 6) {
            throw std::runtime_error("unsupported car body preset");
        }

        CarStateV3& s = car.state;
        s.pos = ReadVec3(reader);
        s.rotMat.forward = ReadVec3(reader);
        s.rotMat.right = ReadVec3(reader);
        s.rotMat.up = ReadVec3(reader);
        s.vel = ReadVec3(reader);
        s.angVel = ReadVec3(reader);
        s.controls = reader.Controls();
        s.hasJumped = reader.U32() != 0;
        s.hasDoubleJumped = reader.U32() != 0;
        s.hasFlipped = reader.U32() != 0;
        s.flipRelTorque = ReadVec3(reader);
        s.jumpTicks = reader.U32();
        s.flipTime = reader.F32();
        s.isFlipping = reader.U32() != 0;
        s.isJumping = reader.U32() != 0;
        s.jumpHoldBroken = reader.U32() != 0;
        s.airTime = reader.F32();
        s.airTimeSinceJump = reader.F32();
        s.boost = reader.F32();
        s.handbrakeVal = reader.F32();
        s.isSupersonic = reader.U32() != 0;
        s.supersonicGraceTimer = reader.F32();
        s.timeSinceBoosted = reader.F32();
        s.boostingTime = reader.F32();
        s.isBoosting = reader.U32() != 0;
        s.isAutoFlipping = reader.U32() != 0;
        s.autoFlipTimer = reader.F32();
        s.autoFlipTorqueScale = reader.F32();
        s.bumpCooldownTimer = reader.F32();
        s.bumpCooldownVictim = reader.U32();
        s.lastExtraHitTick = reader.U64();
        s.hasLastExtraHitTick = reader.U32() != 0;
        s.isDemoed = reader.U32() != 0;
        s.demoRespawnTimer = reader.F32();
        s.isOnGround = reader.U32() != 0;
        for (bool& wheel : s.wheelsWithContact) {
            wheel = reader.U32() != 0;
        }
        s.hasWorldContact = reader.U32() != 0;
        s.worldContactNormal = ReadVec3(reader);
        s.hasPrevControls = reader.U32() != 0;
        s.prevControls = reader.Controls();
        s.hasWheelContactNormals = false;
        for (Vec3& normal : s.wheelContactNormals) {
            normal = Vec3(0.0f, 0.0f, 0.0f);
        }

        scenario.cars.push_back(car);
    }

    if (control_count != scenario.ticks * car_count) {
        throw std::runtime_error("scenario control count does not match ticks * cars");
    }
    scenario.controls.resize(control_count);
    for (CarControls& controls : scenario.controls) {
        controls = reader.Controls();
    }

    if (!reader.AtEnd()) {
        throw std::runtime_error("scenario file has trailing bytes");
    }

    return scenario;
}

void WriteSchema(std::ostream& out) {
    out << "# RGPARITY-TRACE 1\n";
    for (const char* field : {
             "pos.x", "pos.y", "pos.z",
             "rot.f.x", "rot.f.y", "rot.f.z",
             "rot.r.x", "rot.r.y", "rot.r.z",
             "rot.u.x", "rot.u.y", "rot.u.z",
             "vel.x", "vel.y", "vel.z",
             "ang_vel.x", "ang_vel.y", "ang_vel.z",
         }) {
        out << "schema ball " << field << " f32\n";
    }
    for (const char* field : {
             "pos.x", "pos.y", "pos.z",
             "rot.f.x", "rot.f.y", "rot.f.z",
             "rot.r.x", "rot.r.y", "rot.r.z",
             "rot.u.x", "rot.u.y", "rot.u.z",
             "vel.x", "vel.y", "vel.z",
             "ang_vel.x", "ang_vel.y", "ang_vel.z",
             "controls.throttle", "controls.steer", "controls.pitch",
             "controls.yaw", "controls.roll", "controls.jump",
             "controls.boost", "controls.handbrake",
             "has_jumped", "has_double_jumped", "has_flipped",
             "flip_rel_torque.x", "flip_rel_torque.y", "flip_rel_torque.z",
             "jump_ticks", "flip_time",
             "is_flipping", "is_jumping", "jump_hold_broken",
             "air_time", "air_time_since_jump", "boost", "handbrake_val",
             "is_supersonic", "supersonic_grace_timer",
             "time_since_boosted", "boosting_time", "is_boosting",
             "is_auto_flipping", "auto_flip_timer", "auto_flip_torque_scale",
             "bump_cooldown_timer", "bump_cooldown_victim",
             "last_extra_hit_tick", "is_demoed", "demo_respawn_timer",
             "is_on_ground",
             "wheel0_contact", "wheel1_contact", "wheel2_contact",
             "wheel3_contact",
             "has_world_contact",
             "world_contact_normal.x", "world_contact_normal.y",
             "world_contact_normal.z",
             "prev_controls.throttle", "prev_controls.steer",
             "prev_controls.pitch", "prev_controls.yaw",
             "prev_controls.roll", "prev_controls.jump",
             "prev_controls.boost", "prev_controls.handbrake",
         }) {
        const std::string name(field);
        const char* type = "f32";
        if (name == "controls.jump" || name == "controls.boost" ||
            name == "controls.handbrake" || name == "has_jumped" ||
            name == "has_double_jumped" || name == "has_flipped" ||
            name == "is_flipping" || name == "is_jumping" ||
            name == "jump_hold_broken" || name == "is_supersonic" ||
            name == "is_boosting" || name == "is_auto_flipping" ||
            name == "is_demoed" || name == "is_on_ground" ||
            name == "wheel0_contact" || name == "wheel1_contact" ||
            name == "wheel2_contact" || name == "wheel3_contact" ||
            name == "has_world_contact" ||
            name == "prev_controls.jump" || name == "prev_controls.boost" ||
            name == "prev_controls.handbrake") {
            type = "bool";
        } else if (name == "jump_ticks" || name == "bump_cooldown_victim") {
            type = "u32";
        } else if (name == "last_extra_hit_tick") {
            type = "u64";
        }
        out << "schema car " << name << ' ' << type << '\n';
    }
    out << "end_schema\n";
}

class Values {
public:
    void F32(float value) { parts_.push_back(Hex32(FloatBits(value))); }
    void Bool(bool value) { parts_.push_back(value ? "0x00000001" : "0x00000000"); }
    void U32(uint32_t value) { parts_.push_back(Hex32(value)); }
    void U64(uint64_t value) { parts_.push_back(Hex64(value)); }

    void Write(std::ostream& out) const {
        for (const std::string& part : parts_) {
            out << ' ' << part;
        }
        out << '\n';
    }

private:
    std::vector<std::string> parts_;
};

void WriteBallRecord(std::ostream& out, uint32_t tick, const BallStateCompat& ball) {
    Values v;
    v.F32(ball.pos.x);
    v.F32(ball.pos.y);
    v.F32(ball.pos.z);
    v.F32(ball.rotMat.forward.x);
    v.F32(ball.rotMat.forward.y);
    v.F32(ball.rotMat.forward.z);
    v.F32(ball.rotMat.right.x);
    v.F32(ball.rotMat.right.y);
    v.F32(ball.rotMat.right.z);
    v.F32(ball.rotMat.up.x);
    v.F32(ball.rotMat.up.y);
    v.F32(ball.rotMat.up.z);
    v.F32(ball.vel.x);
    v.F32(ball.vel.y);
    v.F32(ball.vel.z);
    v.F32(ball.angVel.x);
    v.F32(ball.angVel.y);
    v.F32(ball.angVel.z);
    out << "record " << tick << " ball -1";
    v.Write(out);
}

void WriteControls(Values& v, const CarControls& c) {
    v.F32(c.throttle);
    v.F32(c.steer);
    v.F32(c.pitch);
    v.F32(c.yaw);
    v.F32(c.roll);
    v.Bool(c.jump != 0);
    v.Bool(c.boost != 0);
    v.Bool(c.handbrake != 0);
}

void WriteCarRecord(std::ostream& out, uint32_t tick, uint32_t index, const CarStateV3& s) {
    Values v;
    v.F32(s.pos.x);
    v.F32(s.pos.y);
    v.F32(s.pos.z);
    v.F32(s.rotMat.forward.x);
    v.F32(s.rotMat.forward.y);
    v.F32(s.rotMat.forward.z);
    v.F32(s.rotMat.right.x);
    v.F32(s.rotMat.right.y);
    v.F32(s.rotMat.right.z);
    v.F32(s.rotMat.up.x);
    v.F32(s.rotMat.up.y);
    v.F32(s.rotMat.up.z);
    v.F32(s.vel.x);
    v.F32(s.vel.y);
    v.F32(s.vel.z);
    v.F32(s.angVel.x);
    v.F32(s.angVel.y);
    v.F32(s.angVel.z);
    WriteControls(v, s.controls);
    v.Bool(s.hasJumped);
    v.Bool(s.hasDoubleJumped);
    v.Bool(s.hasFlipped);
    v.F32(s.flipRelTorque.x);
    v.F32(s.flipRelTorque.y);
    v.F32(s.flipRelTorque.z);
    v.U32(s.jumpTicks);
    v.F32(s.flipTime);
    v.Bool(s.isFlipping);
    v.Bool(s.isJumping);
    v.Bool(s.jumpHoldBroken);
    v.F32(s.airTime);
    v.F32(s.airTimeSinceJump);
    v.F32(s.boost);
    v.F32(s.handbrakeVal);
    v.Bool(s.isSupersonic);
    v.F32(s.supersonicGraceTimer);
    v.F32(s.timeSinceBoosted);
    v.F32(s.boostingTime);
    v.Bool(s.isBoosting);
    v.Bool(s.isAutoFlipping);
    v.F32(s.autoFlipTimer);
    v.F32(s.autoFlipTorqueScale);
    v.F32(s.bumpCooldownTimer);
    v.U32(s.bumpCooldownVictim);
    v.U64(s.lastExtraHitTick);
    v.Bool(s.isDemoed);
    v.F32(s.demoRespawnTimer);
    v.Bool(s.isOnGround);
    for (bool wheel : s.wheelsWithContact) {
        v.Bool(wheel);
    }
    v.Bool(s.hasWorldContact);
    v.F32(s.worldContactNormal.x);
    v.F32(s.worldContactNormal.y);
    v.F32(s.worldContactNormal.z);
    WriteControls(v, s.prevControls);
    out << "record " << tick << " car " << index;
    v.Write(out);
}

void RunScenario(const Scenario& scenario, const std::string& trace_path,
                 bool native_sse_math) {
    ArenaConfig arena_config;
    arena_config.noBallRot = scenario.no_ball_rot;
    arena_config.nativeSseMath = native_sse_math;

    Arena* arena = Arena::Create(scenario.mode, arena_config, scenario.tick_rate);
    if (arena == nullptr) {
        throw std::runtime_error("RocketGPU Arena::Create returned null");
    }

    for (const CarInput& input : scenario.cars) {
        Car* car = arena->AddCar(input.team, CarConfigForPreset(input.body));
        if (car == nullptr) {
            throw std::runtime_error("RocketGPU Arena::AddCar returned null");
        }
    }

    arena->ball->SetState(scenario.ball);

    for (size_t i = 0; i < scenario.cars.size(); ++i) {
        if (scenario.cars[i].index != i) {
            throw std::runtime_error("scenario car indices must be dense and ordered");
        }
        arena->cars[i]->SetStateV3(scenario.cars[i].state);
    }

    std::ofstream out(trace_path);
    if (!out) {
        throw std::runtime_error("cannot open trace output: " + trace_path);
    }

    WriteSchema(out);
    WriteBallRecord(out, 0, arena->ball->GetState());
    for (size_t i = 0; i < arena->cars.size(); ++i) {
        WriteCarRecord(out, 0, static_cast<uint32_t>(i), arena->cars[i]->GetStateV3());
    }

    const size_t car_count = scenario.cars.size();
    for (uint32_t tick = 0; tick < scenario.ticks; ++tick) {
        for (size_t i = 0; i < car_count; ++i) {
            arena->cars[i]->SetControls(scenario.controls[tick * car_count + i]);
        }
        arena->Step(1);

        WriteBallRecord(out, tick + 1, arena->ball->GetState());
        for (size_t i = 0; i < car_count; ++i) {
            WriteCarRecord(out, tick + 1, static_cast<uint32_t>(i),
                           arena->cars[i]->GetStateV3());
        }
    }

    if (!out) {
        throw std::runtime_error("failed to write trace output");
    }
}

void PrintUsage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " --scenario FILE --trace FILE [--mesh-dir DIR]"
              << " [--native-sse-math]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string scenario_path;
    std::string trace_path;
    std::string mesh_dir;
    bool native_sse_math = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--scenario" && i + 1 < argc) {
            scenario_path = argv[++i];
        } else if (arg == "--trace" && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (arg == "--mesh-dir" && i + 1 < argc) {
            mesh_dir = argv[++i];
        } else if (arg == "--native-sse-math") {
            native_sse_math = true;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << '\n';
            PrintUsage(argv[0]);
            return 2;
        }
    }

    if (scenario_path.empty() || trace_path.empty()) {
        PrintUsage(argv[0]);
        return 2;
    }

    if (!mesh_dir.empty()) {
        setenv("ROCKETGPU_COLLISION_MESH_DIR", mesh_dir.c_str(), 1);
    }

    try {
        const Scenario scenario = ReadScenario(scenario_path);
        RunScenario(scenario, trace_path, native_sse_math);
    } catch (const std::exception& error) {
        std::cerr << "reference error: " << error.what() << '\n';
        return 1;
    } catch (...) {
        std::cerr << "reference error: unknown exception\n";
        return 1;
    }

    return 0;
}
