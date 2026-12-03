// RocketGPU state worker for the RLPR exact metric.
//
// This program is an opt-in external worker. The Rust metric starts one
// process for each recording job. Each replay window uses a fresh Soccar
// arena. The worker reads a binary protocol from stdin and writes only
// protocol frames to stdout. Diagnostics go to stderr.
//
// The worker restores the seed car and ball state with the RocketGPU compat
// API. It also applies the recorded world contact normal and the recorded
// wheel contact set, including a set with no contact, the captured car and
// ball inverse inertia, the known boost pad cooldowns, and the validated v12
// ball sleep state. The seed controls are the controls that produced the seed
// row. The first target controls are the next input. It does not restore
// collision manifolds, warmstart impulses, ball interpolation, or the full
// native state.
//
// In recorded-pad windows, the worker disables simulated pickups and adds
// recorded credits before or after each target step. Cars still use boost.
//
// Build this target with the strict portable scalar CPU profile. Do not use
// CUDA, ISPC, native CPU tuning, or PGO for fixture data.

#include <rocketgpu/rocketsim_compat.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(ROCKETGPU_PARITY_STRICT_CPU) && \
    (defined(ROCKETGPU_CPU_ISPC) || defined(ROCKETGPU_USE_CUDA))
#error "rg_rlpr_worker: strict CPU profile has ISPC or CUDA enabled"
#endif

namespace {

namespace rg = rocketgpu;
namespace rc = rocketgpu::compat;

using rg::CarConfig;
using rg::CarControls;
using rg::Team;
using rg::Vec3;
using rc::Arena;
using rc::ArenaConfig;
using rc::BallStateCompat;
using rc::Car;
using rc::CarStateV3;
using rc::GameMode;

// Protocol constants. The Rust side uses the same values.
constexpr uint16_t kProtocolVersion = 2;
constexpr uint32_t kReadyMagic = 0x57524752u;          // "RGRW"
constexpr uint32_t kWindowRequestMagic = 0x51524752u;  // "RGRQ"
constexpr uint32_t kWindowResponseMagic = 0x53524752u; // "RGRS"
constexpr uint32_t kFrameMagic = 0x46475252u;          // "RRGF"
constexpr uint32_t kErrorFrameMagic = 0x45475252u;     // "RRGE"
constexpr uint32_t kShutdownRequestMagic = 0x44475252u; // "RRGD"
constexpr uint32_t kShutdownResponseMagic = 0x41475252u; // "RRGA"

constexpr size_t kMaxCars = 8;
constexpr size_t kMaxPads = 64;
constexpr uint32_t kMaxWindowTargets = 120000;
constexpr size_t kMaxMessageBytes = 1u << 20;
// The engines use different pad heights and slightly different diagonal pad Y positions.
constexpr float kPadMatchToleranceUu = 4.0f;

// Seed car flag bits.
constexpr uint32_t kCarHasJumped = 1u << 0;
constexpr uint32_t kCarHasDoubleJumped = 1u << 1;
constexpr uint32_t kCarHasFlipped = 1u << 2;
constexpr uint32_t kCarIsFlipping = 1u << 3;
constexpr uint32_t kCarIsJumping = 1u << 4;
constexpr uint32_t kCarJumpHoldBroken = 1u << 5;
constexpr uint32_t kCarIsSupersonic = 1u << 6;
constexpr uint32_t kCarIsBoosting = 1u << 7;
constexpr uint32_t kCarIsAutoFlipping = 1u << 8;
constexpr uint32_t kCarIsDemoed = 1u << 9;
constexpr uint32_t kCarIsOnGround = 1u << 10;
constexpr uint32_t kCarHasWorldContact = 1u << 11;
constexpr uint32_t kCarSuppressExtraHit = 1u << 12;
constexpr uint32_t kCarHasInvInertia = 1u << 13;
constexpr uint32_t kKnownCarFlags = (1u << 14) - 1u;

// Seed ball flag bits.
constexpr uint32_t kBallHasSleep = 1u << 0;
constexpr uint32_t kBallHasInvInertia = 1u << 1;
constexpr uint32_t kKnownBallFlags = (1u << 2) - 1u;

// Control button bits.
constexpr uint8_t kButtonJump = 1u << 0;
constexpr uint8_t kButtonBoost = 1u << 1;
constexpr uint8_t kButtonHandbrake = 1u << 2;
constexpr uint8_t kKnownButtons = (1u << 3) - 1u;

constexpr size_t kFloatsPerBody = 18;  // pos, forward, right, up, vel, ang vel
constexpr size_t kInvInertiaBytes = 3 * sizeof(Vec3);
constexpr size_t kBallInvInertiaValidBytes = sizeof(uint32_t);
static_assert(sizeof(float) == sizeof(uint32_t), "f32 wire format needs 32-bit floats");
static_assert(sizeof(Vec3) == 3 * sizeof(float), "Vec3 rows must be three packed floats");
static_assert(kInvInertiaBytes == 36, "car and ball inverse inertia rows are 36 bytes");

size_t PopCount(uint16_t value) {
    size_t count = 0;
    while (value != 0) {
        count += value & 1u;
        value = static_cast<uint16_t>(value >> 1);
    }
    return count;
}

void PrintUsage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " --mesh-dir DIR --dodge-deadzone HEX32 --bodies I,... --teams 0|1,...\n";
}

void RequireFinite(float value, const char* field) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(field) + " is not finite");
    }
}

void RequireFinite(const Vec3& value, const char* field) {
    RequireFinite(value.x, field);
    RequireFinite(value.y, field);
    RequireFinite(value.z, field);
}

uint32_t ParseU32(const std::string& text, int base, const char* what) {
    if (text.empty()) {
        throw std::invalid_argument(std::string(what) + " has an empty entry");
    }
    size_t consumed = 0;
    unsigned long value = 0;
    try {
        value = std::stoul(text, &consumed, base);
    } catch (const std::exception&) {
        throw std::invalid_argument(std::string(what) + " is not a number: " + text);
    }
    if (consumed != text.size() || value > 0xfffffffful) {
        throw std::invalid_argument(std::string(what) + " is not a valid 32-bit value: " + text);
    }
    return static_cast<uint32_t>(value);
}

std::vector<std::string> SplitCsv(const std::string& text) {
    std::vector<std::string> out;
    if (text.empty()) {
        return out;
    }
    size_t start = 0;
    for (;;) {
        const size_t comma = text.find(',', start);
        if (comma == std::string::npos) {
            out.push_back(text.substr(start));
            return out;
        }
        out.push_back(text.substr(start, comma - start));
        start = comma + 1;
    }
}

struct Setup {
    std::string mesh_dir;
    std::vector<uint8_t> bodies;
    std::vector<uint8_t> teams;
    float dodge_deadzone = 0.5f;
};

Setup ParseArgs(int argc, char** argv) {
    Setup setup;
    std::string bodies_text;
    std::string teams_text;
    std::string dodge_text = "3f000000";

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto take_value = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                throw std::invalid_argument(std::string(name) + " needs a value");
            }
            return argv[++i];
        };
        if (arg == "--mesh-dir") {
            setup.mesh_dir = take_value("--mesh-dir");
        } else if (arg == "--dodge-deadzone") {
            dodge_text = take_value("--dodge-deadzone");
        } else if (arg == "--bodies") {
            bodies_text = take_value("--bodies");
        } else if (arg == "--teams") {
            teams_text = take_value("--teams");
        } else {
            throw std::invalid_argument("unknown argument: " + arg);
        }
    }

    if (setup.mesh_dir.empty()) {
        throw std::invalid_argument("--mesh-dir is required");
    }
    if (bodies_text.empty() != teams_text.empty()) {
        throw std::invalid_argument("--bodies and --teams must both be empty or both be present");
    }
    if (!bodies_text.empty()) {
        for (const std::string& item : SplitCsv(bodies_text)) {
            const uint32_t body = ParseU32(item, 10, "--bodies entry");
            if (body > 6) {
                throw std::invalid_argument("--bodies entry must be 0..6 (Octane..Psyclops)");
            }
            setup.bodies.push_back(static_cast<uint8_t>(body));
        }
        for (const std::string& item : SplitCsv(teams_text)) {
            const uint32_t team = ParseU32(item, 10, "--teams entry");
            if (team > 1) {
                throw std::invalid_argument("--teams entry must be 0 (Blue) or 1 (Orange)");
            }
            setup.teams.push_back(static_cast<uint8_t>(team));
        }
    }
    if (setup.bodies.size() != setup.teams.size()) {
        throw std::invalid_argument("--bodies and --teams must have the same size");
    }
    if (setup.bodies.size() > kMaxCars) {
        throw std::invalid_argument("--bodies holds more than 8 cars");
    }

    const uint32_t bits = ParseU32(dodge_text, 16, "--dodge-deadzone");
    std::memcpy(&setup.dodge_deadzone, &bits, sizeof(bits));
    if (!std::isfinite(setup.dodge_deadzone)) {
        throw std::invalid_argument("--dodge-deadzone is not finite");
    }
    return setup;
}

CarConfig PresetConfig(uint8_t body) {
    switch (body) {
    case 0:
        return rg::OctaneConfig();
    case 1:
        return rg::DominusConfig();
    case 2:
        return rg::PlankConfig();
    case 3:
        return rg::BreakoutConfig();
    case 4:
        return rg::HybridConfig();
    case 5:
        return rg::MercConfig();
    case 6:
        return rg::PsyclopsConfig();
    default:
        throw std::invalid_argument("unknown body preset index " + std::to_string(body));
    }
}

// Little-endian reader. It never serializes floats as decimal text.
class BinaryReader {
public:
    bool U8(uint8_t& out) {
        char value = 0;
        std::cin.read(&value, 1);
        if (std::cin.gcount() != 1) {
            return false;
        }
        out = static_cast<uint8_t>(value);
        return true;
    }
    bool U16(uint16_t& out) {
        uint8_t bytes[2];
        if (!Bytes(bytes, 2)) {
            return false;
        }
        out = static_cast<uint16_t>(bytes[0]) | (static_cast<uint16_t>(bytes[1]) << 8);
        return true;
    }
    bool U32(uint32_t& out) {
        uint8_t bytes[4];
        if (!Bytes(bytes, 4)) {
            return false;
        }
        out = static_cast<uint32_t>(bytes[0]) | (static_cast<uint32_t>(bytes[1]) << 8) |
              (static_cast<uint32_t>(bytes[2]) << 16) | (static_cast<uint32_t>(bytes[3]) << 24);
        return true;
    }
    bool I32(int32_t& out) {
        uint32_t bits = 0;
        if (!U32(bits)) {
            return false;
        }
        std::memcpy(&out, &bits, sizeof(bits));
        return true;
    }
    bool F32(float& out) {
        uint32_t bits = 0;
        if (!U32(bits)) {
            return false;
        }
        std::memcpy(&out, &bits, sizeof(bits));
        return true;
    }
    bool Vec3(Vec3& out) { return F32(out.x) && F32(out.y) && F32(out.z); }
    bool Bytes(void* dst, size_t count) {
        if (count == 0) {
            return true;
        }
        std::cin.read(static_cast<char*>(dst), static_cast<std::streamsize>(count));
        return std::cin.gcount() == static_cast<std::streamsize>(count);
    }
};

// Little-endian writer. It writes one buffer per frame or response.
class BinaryWriter {
public:
    void U8(uint8_t value) { data_.push_back(value); }
    void U16(uint16_t value) {
        U8(static_cast<uint8_t>(value & 0xffu));
        U8(static_cast<uint8_t>((value >> 8) & 0xffu));
    }
    void U32(uint32_t value) {
        U8(static_cast<uint8_t>(value & 0xffu));
        U8(static_cast<uint8_t>((value >> 8) & 0xffu));
        U8(static_cast<uint8_t>((value >> 16) & 0xffu));
        U8(static_cast<uint8_t>((value >> 24) & 0xffu));
    }
    void I32(int32_t value) {
        uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        U32(bits);
    }
    void F32(float value) {
        uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        U32(bits);
    }
    void Vec3(const Vec3& value) {
        F32(value.x);
        F32(value.y);
        F32(value.z);
    }
    void String(const std::string& text) {
        U32(static_cast<uint32_t>(text.size()));
        data_.insert(data_.end(), text.begin(), text.end());
    }
    bool Flush() {
        if (!data_.empty()) {
            std::cout.write(reinterpret_cast<const char*>(data_.data()),
                            static_cast<std::streamsize>(data_.size()));
        }
        std::cout.flush();
        return static_cast<bool>(std::cout);
    }

private:
    std::vector<uint8_t> data_;
};

struct WireControls {
    float throttle = 0.0f;
    float steer = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    float roll = 0.0f;
    uint8_t buttons = 0;
};

struct WireSeedCar {
    uint32_t flags = 0;
    Vec3 pos{};
    Vec3 forward{1.0f, 0.0f, 0.0f};
    Vec3 right{0.0f, 1.0f, 0.0f};
    Vec3 up{0.0f, 0.0f, 1.0f};
    Vec3 vel{};
    Vec3 ang_vel{};
    WireControls controls{};
    Vec3 flip_rel_torque{};
    uint32_t jump_ticks = 0;
    float flip_time = 0.0f;
    float air_time = 0.0f;
    float air_time_since_jump = 0.0f;
    float boost = 0.0f;
    float handbrake_val = 0.0f;
    float supersonic_grace_timer = 0.0f;
    float time_since_boosted = 0.0f;
    float boosting_time = 0.0f;
    float auto_flip_timer = 0.0f;
    float auto_flip_torque_scale = 0.0f;
    float bump_cooldown_timer = 0.0f;
    int32_t bump_cooldown_victim = -1;
    float demo_respawn_timer = 0.0f;
    Vec3 world_contact_normal{};
    std::array<uint8_t, 4> wheel_has_contact{};
    std::array<Vec3, 4> wheel_contact_normal{};
    std::array<Vec3, 3> inv_inertia_rows{};
};

struct WireSeedBall {
    uint32_t flags = 0;
    Vec3 pos{};
    Vec3 forward{1.0f, 0.0f, 0.0f};
    Vec3 right{0.0f, 1.0f, 0.0f};
    Vec3 up{0.0f, 0.0f, 1.0f};
    Vec3 vel{};
    Vec3 ang_vel{};
    uint32_t activation_state = 1;
    float deactivation_time = 0.0f;
    std::array<Vec3, 3> inv_inertia_rows{};
};

struct WirePad {
    Vec3 pos{};
    float cooldown = 0.0f;
};

// One boost credit from the RLPR metric. The amount is a boost fraction.
struct WireCredit {
    uint8_t slot = 0;       // original roster slot
    uint8_t before_step = 0;
    float amount = 0.0f;    // 0 < amount <= 1
};

struct WindowRequest {
    uint32_t window_id = 0;
    uint16_t car_count = 0;
    uint16_t car_mask = 0;
    uint32_t target_count = 0;
    uint16_t pad_count = 0;
    bool use_recorded_pads = false;
    std::vector<WireSeedCar> cars;
    WireSeedBall ball;
    std::vector<WirePad> pads;
    std::vector<WireControls> controls;
    std::vector<std::vector<WireCredit>> credits;
};

bool ReadControls(BinaryReader& reader, WireControls& out) {
    return reader.F32(out.throttle) && reader.F32(out.steer) && reader.F32(out.pitch) &&
           reader.F32(out.yaw) && reader.F32(out.roll) && reader.U8(out.buttons);
}

bool ReadSeedCar(BinaryReader& reader, WireSeedCar& out) {
    if (!reader.U32(out.flags) || !reader.Vec3(out.pos) || !reader.Vec3(out.forward) ||
        !reader.Vec3(out.right) || !reader.Vec3(out.up) || !reader.Vec3(out.vel) ||
        !reader.Vec3(out.ang_vel) || !ReadControls(reader, out.controls) ||
        !reader.Vec3(out.flip_rel_torque) || !reader.U32(out.jump_ticks) ||
        !reader.F32(out.flip_time) || !reader.F32(out.air_time) ||
        !reader.F32(out.air_time_since_jump) || !reader.F32(out.boost) ||
        !reader.F32(out.handbrake_val) || !reader.F32(out.supersonic_grace_timer) ||
        !reader.F32(out.time_since_boosted) || !reader.F32(out.boosting_time) ||
        !reader.F32(out.auto_flip_timer) || !reader.F32(out.auto_flip_torque_scale) ||
        !reader.F32(out.bump_cooldown_timer) || !reader.I32(out.bump_cooldown_victim) ||
        !reader.F32(out.demo_respawn_timer)) {
        return false;
    }
    if ((out.flags & kCarHasWorldContact) != 0 && !reader.Vec3(out.world_contact_normal)) {
        return false;
    }
    for (size_t wheel = 0; wheel < 4; ++wheel) {
        if (!reader.U8(out.wheel_has_contact[wheel]) ||
            !reader.Vec3(out.wheel_contact_normal[wheel])) {
            return false;
        }
    }
    if ((out.flags & kCarHasInvInertia) != 0) {
        for (Vec3& row : out.inv_inertia_rows) {
            if (!reader.Vec3(row)) {
                return false;
            }
        }
    }
    return true;
}

bool ReadSeedBall(BinaryReader& reader, WireSeedBall& out) {
    if (!reader.U32(out.flags) || !reader.Vec3(out.pos) || !reader.Vec3(out.forward) ||
        !reader.Vec3(out.right) || !reader.Vec3(out.up) || !reader.Vec3(out.vel) ||
        !reader.Vec3(out.ang_vel)) {
        return false;
    }
    if ((out.flags & kBallHasSleep) != 0) {
        if (!reader.U32(out.activation_state) || !reader.F32(out.deactivation_time)) {
            return false;
        }
    }
    if ((out.flags & kBallHasInvInertia) != 0) {
        for (Vec3& row : out.inv_inertia_rows) {
            if (!reader.Vec3(row)) {
                return false;
            }
        }
    }
    return true;
}

bool ReadWindowRequest(BinaryReader& reader, WindowRequest& out) {
    uint16_t version = 0;
    if (!reader.U16(version)) {
        std::cerr << "rg_rlpr_worker: request header is incomplete\n";
        return false;
    }
    if (version != kProtocolVersion) {
        std::cerr << "rg_rlpr_worker: protocol version mismatch: " << version << '\n';
        return false;
    }
    if (!reader.U32(out.window_id) || !reader.U16(out.car_count) ||
        !reader.U16(out.car_mask) || !reader.U32(out.target_count) ||
        !reader.U16(out.pad_count)) {
        std::cerr << "rg_rlpr_worker: request header is incomplete\n";
        return false;
    }
    uint8_t use_recorded_pads = 0;
    if (!reader.U8(use_recorded_pads)) {
        std::cerr << "rg_rlpr_worker: request header is incomplete\n";
        return false;
    }
    if (use_recorded_pads > 1) {
        std::cerr << "rg_rlpr_worker: recorded pad flag is not 0 or 1\n";
        return false;
    }
    out.use_recorded_pads = use_recorded_pads != 0;
    if (out.car_count > kMaxCars || out.target_count > kMaxWindowTargets ||
        out.pad_count > kMaxPads) {
        std::cerr << "rg_rlpr_worker: request count is out of range\n";
        return false;
    }
    if (out.use_recorded_pads && out.pad_count != 0) {
        std::cerr << "rg_rlpr_worker: recorded pads carry pad seeds\n";
        return false;
    }
    if ((out.car_mask >> out.car_count) != 0) {
        std::cerr << "rg_rlpr_worker: car mask has bits outside the roster\n";
        return false;
    }
    const size_t available_count = PopCount(out.car_mask);

    out.cars.resize(available_count);
    for (size_t i = 0; i < out.cars.size(); ++i) {
        if (!ReadSeedCar(reader, out.cars[i])) {
            std::cerr << "rg_rlpr_worker: seed car " << i << " is incomplete\n";
            return false;
        }
    }
    if (!ReadSeedBall(reader, out.ball)) {
        std::cerr << "rg_rlpr_worker: seed ball is incomplete\n";
        return false;
    }
    out.pads.resize(out.pad_count);
    for (size_t i = 0; i < out.pads.size(); ++i) {
        if (!reader.Vec3(out.pads[i].pos) || !reader.F32(out.pads[i].cooldown)) {
            std::cerr << "rg_rlpr_worker: pad " << i << " is incomplete\n";
            return false;
        }
    }
    const size_t control_count =
        static_cast<size_t>(out.target_count) * available_count;
    out.controls.resize(control_count);
    for (size_t i = 0; i < out.controls.size(); ++i) {
        if (!ReadControls(reader, out.controls[i])) {
            std::cerr << "rg_rlpr_worker: control record " << i << " is incomplete\n";
            return false;
        }
    }
    if (!out.use_recorded_pads) {
        return true;
    }
    out.credits.resize(out.target_count);
    for (size_t target = 0; target < out.credits.size(); ++target) {
        uint8_t credit_count = 0;
        if (!reader.U8(credit_count)) {
            std::cerr << "rg_rlpr_worker: credit count for target " << target
                      << " is incomplete\n";
            return false;
        }
        if (credit_count > kMaxPads) {
            std::cerr << "rg_rlpr_worker: credit count for target " << target
                      << " is out of range\n";
            return false;
        }
        out.credits[target].resize(credit_count);
        for (size_t c = 0; c < credit_count; ++c) {
            WireCredit& credit = out.credits[target][c];
            if (!reader.U8(credit.slot) || !reader.U8(credit.before_step) ||
                !reader.F32(credit.amount)) {
                std::cerr << "rg_rlpr_worker: credit " << c << " for target " << target
                          << " is incomplete\n";
                return false;
            }
        }
    }
    return true;
}

bool WriteReady(uint16_t car_count, uint32_t status, const std::string& message) {
    BinaryWriter writer;
    writer.U32(kReadyMagic);
    writer.U16(kProtocolVersion);
    writer.U16(car_count);
    writer.U32(status);
    if (status != 0) {
        writer.String(message);
    }
    return writer.Flush();
}

bool WriteShutdownResponse() {
    BinaryWriter writer;
    writer.U32(kShutdownResponseMagic);
    writer.U16(kProtocolVersion);
    writer.U32(0);
    return writer.Flush();
}

bool WriteWindowResponse(uint32_t window_id, uint32_t status, uint16_t car_count,
                         uint32_t frame_count, const std::string& message) {
    BinaryWriter writer;
    writer.U32(kWindowResponseMagic);
    writer.U16(kProtocolVersion);
    writer.U32(window_id);
    writer.U32(status);
    writer.U16(car_count);
    writer.U32(frame_count);
    if (status != 0) {
        writer.String(message);
    }
    return writer.Flush();
}

bool WriteWindowError(uint32_t window_id, uint16_t car_count, const std::string& message) {
    return WriteWindowResponse(window_id, 1, car_count, 0, message);
}

bool WriteFrameError(uint32_t frame_index, const std::string& message) {
    BinaryWriter writer;
    writer.U32(kErrorFrameMagic);
    writer.U32(frame_index);
    writer.String(message);
    return writer.Flush();
}

struct FrameBody {
    std::array<float, kFloatsPerBody> values{};
};

void FillPhys(FrameBody& out, const rc::PhysState& state) {
    size_t k = 0;
    out.values[k++] = state.pos.x;
    out.values[k++] = state.pos.y;
    out.values[k++] = state.pos.z;
    out.values[k++] = state.rotMat.forward.x;
    out.values[k++] = state.rotMat.forward.y;
    out.values[k++] = state.rotMat.forward.z;
    out.values[k++] = state.rotMat.right.x;
    out.values[k++] = state.rotMat.right.y;
    out.values[k++] = state.rotMat.right.z;
    out.values[k++] = state.rotMat.up.x;
    out.values[k++] = state.rotMat.up.y;
    out.values[k++] = state.rotMat.up.z;
    out.values[k++] = state.vel.x;
    out.values[k++] = state.vel.y;
    out.values[k++] = state.vel.z;
    out.values[k++] = state.angVel.x;
    out.values[k++] = state.angVel.y;
    out.values[k++] = state.angVel.z;
}

void FillCar(FrameBody& out, const CarStateV3& state) {
    size_t k = 0;
    out.values[k++] = state.pos.x;
    out.values[k++] = state.pos.y;
    out.values[k++] = state.pos.z;
    out.values[k++] = state.rotMat.forward.x;
    out.values[k++] = state.rotMat.forward.y;
    out.values[k++] = state.rotMat.forward.z;
    out.values[k++] = state.rotMat.right.x;
    out.values[k++] = state.rotMat.right.y;
    out.values[k++] = state.rotMat.right.z;
    out.values[k++] = state.rotMat.up.x;
    out.values[k++] = state.rotMat.up.y;
    out.values[k++] = state.rotMat.up.z;
    out.values[k++] = state.vel.x;
    out.values[k++] = state.vel.y;
    out.values[k++] = state.vel.z;
    out.values[k++] = state.angVel.x;
    out.values[k++] = state.angVel.y;
    out.values[k++] = state.angVel.z;
}

bool WriteFrame(uint32_t frame_index, const std::vector<FrameBody>& bodies) {
    BinaryWriter writer;
    writer.U32(kFrameMagic);
    writer.U32(frame_index);
    writer.U16(static_cast<uint16_t>(bodies.size()));
    for (const FrameBody& body : bodies) {
        for (float value : body.values) {
            writer.F32(value);
        }
    }
    return writer.Flush();
}

CarControls ToControls(const WireControls& wire) {
    CarControls controls;
    controls.throttle = wire.throttle;
    controls.steer = wire.steer;
    controls.pitch = wire.pitch;
    controls.yaw = wire.yaw;
    controls.roll = wire.roll;
    controls.jump = (wire.buttons & kButtonJump) != 0;
    controls.boost = (wire.buttons & kButtonBoost) != 0;
    controls.handbrake = (wire.buttons & kButtonHandbrake) != 0;
    return controls;
}

void ValidateControls(const WireControls& controls, size_t index) {
    if ((controls.buttons & ~kKnownButtons) != 0) {
        throw std::invalid_argument("control record " + std::to_string(index) +
                                    " has unknown button bits");
    }
    RequireFinite(controls.throttle, "control throttle");
    RequireFinite(controls.steer, "control steer");
    RequireFinite(controls.pitch, "control pitch");
    RequireFinite(controls.yaw, "control yaw");
    RequireFinite(controls.roll, "control roll");
}

std::unique_ptr<Arena> MakeArena(const Setup& setup, const std::vector<int>& slots,
                                 bool disable_simulated_pads = false) {
    ArenaConfig config;
    // Match the RocketSim Soccar default: the ball rotates.
    config.noBallRot = false;
    // Keep the portable scalar path. Do not select native SSE normalization.
    config.nativeSseMath = false;
    if (disable_simulated_pads) {
        // A recorded window receives its boost from RLPR credits. An empty
        // custom pad list gives the arena no simulated pad. Car boost stays on.
        config.useCustomBoostPads = true;
    }

    std::unique_ptr<Arena> arena(Arena::Create(GameMode::SOCCAR, config, 120.0f));
    if (!arena) {
        throw std::runtime_error("RocketGPU Arena::Create returned null");
    }
    arena->SetRespawnRngSeed(0);
    for (size_t i = 0; i < slots.size(); ++i) {
        const int slot = slots[i];
        if (slot < 0 || static_cast<size_t>(slot) >= setup.bodies.size()) {
            throw std::runtime_error("available car slot is outside the roster");
        }
        CarConfig car_config = PresetConfig(setup.bodies[static_cast<size_t>(slot)]);
        car_config.dodge_deadzone = setup.dodge_deadzone;
        const Team team = setup.teams[static_cast<size_t>(slot)] == 0 ? Team::Blue : Team::Orange;
        Car* car = arena->AddCar(team, car_config);
        if (car == nullptr) {
            throw std::runtime_error("RocketGPU Arena::AddCar returned null");
        }
        if (car->id != static_cast<uint32_t>(i + 1)) {
            throw std::runtime_error("RocketGPU car id does not follow recording order");
        }
    }
    return arena;
}

void ApplySeedCar(Car& car, const WireSeedCar& in, size_t car_count, size_t slot,
                  const std::vector<int32_t>& slot_to_compat_id) {
    if ((in.flags & ~kKnownCarFlags) != 0) {
        throw std::invalid_argument("seed car has unknown flag bits");
    }
    ValidateControls(in.controls, slot);
    RequireFinite(in.pos, "seed car pos");
    RequireFinite(in.forward, "seed car forward");
    RequireFinite(in.right, "seed car right");
    RequireFinite(in.up, "seed car up");
    RequireFinite(in.vel, "seed car vel");
    RequireFinite(in.ang_vel, "seed car ang vel");
    RequireFinite(in.flip_rel_torque, "seed car flip rel torque");
    RequireFinite(in.flip_time, "seed car flip time");
    RequireFinite(in.air_time, "seed car air time");
    RequireFinite(in.air_time_since_jump, "seed car air time since jump");
    RequireFinite(in.boost, "seed car boost");
    RequireFinite(in.handbrake_val, "seed car handbrake value");
    RequireFinite(in.supersonic_grace_timer, "seed car supersonic grace timer");
    RequireFinite(in.time_since_boosted, "seed car time since boosted");
    RequireFinite(in.boosting_time, "seed car boosting time");
    RequireFinite(in.auto_flip_timer, "seed car auto flip timer");
    RequireFinite(in.auto_flip_torque_scale, "seed car auto flip torque scale");
    RequireFinite(in.bump_cooldown_timer, "seed car bump cooldown timer");
    RequireFinite(in.demo_respawn_timer, "seed car demo respawn timer");

    if (in.bump_cooldown_victim < -1 ||
        in.bump_cooldown_victim >= static_cast<int32_t>(car_count)) {
        throw std::invalid_argument("seed car bump victim is not a recording slot");
    }
    if ((in.flags & kCarHasWorldContact) != 0) {
        RequireFinite(in.world_contact_normal, "seed car world contact normal");
    }
    for (const Vec3& normal : in.wheel_contact_normal) {
        RequireFinite(normal, "seed car wheel contact normal");
    }
    if ((in.flags & kCarHasInvInertia) != 0) {
        for (const Vec3& row : in.inv_inertia_rows) {
            RequireFinite(row, "seed car inverse inertia row");
        }
    }

    const auto flag = [&](uint32_t bit) { return (in.flags & bit) != 0; };

    CarStateV3 state;
    state.pos = in.pos;
    state.rotMat.forward = in.forward;
    state.rotMat.right = in.right;
    state.rotMat.up = in.up;
    state.vel = in.vel;
    state.angVel = in.ang_vel;

    // The wire seed carries the controls that produced this state. They are
    // the replay previous controls, not the next controls.
    state.prevControls = ToControls(in.controls);
    state.hasPrevControls = true;
    // RocketGPU infers a jump or flip start from CarStateV3.controls and
    // clears the captured flags at timer zero. A captured replay state already
    // has its flags, so mask only the jump bit for the state import. The real
    // next input is installed with SetControls before the first step.
    state.controls = state.prevControls;
    state.controls.jump = false;

    state.hasJumped = flag(kCarHasJumped);
    state.hasDoubleJumped = flag(kCarHasDoubleJumped);
    state.hasFlipped = flag(kCarHasFlipped);
    state.flipRelTorque = in.flip_rel_torque;
    state.jumpTicks = in.jump_ticks;
    state.flipTime = in.flip_time;
    state.isFlipping = flag(kCarIsFlipping);
    state.isJumping = flag(kCarIsJumping);
    state.jumpHoldBroken = flag(kCarJumpHoldBroken);
    state.airTime = in.air_time;
    state.airTimeSinceJump = in.air_time_since_jump;
    state.boost = in.boost;
    state.handbrakeVal = in.handbrake_val;
    state.isSupersonic = flag(kCarIsSupersonic);
    state.supersonicGraceTimer = in.supersonic_grace_timer;
    state.timeSinceBoosted = in.time_since_boosted;
    state.boostingTime = in.boosting_time;
    state.isBoosting = flag(kCarIsBoosting);
    state.isAutoFlipping = flag(kCarIsAutoFlipping);
    state.autoFlipTimer = in.auto_flip_timer;
    state.autoFlipTorqueScale = in.auto_flip_torque_scale;

    state.bumpCooldownTimer = std::max(0.0f, in.bump_cooldown_timer);
    state.bumpCooldownVictim = 0;
    if (in.bump_cooldown_victim >= 0 && state.bumpCooldownTimer > 0.0f) {
        const int32_t victim_id =
            slot_to_compat_id[static_cast<size_t>(in.bump_cooldown_victim)];
        if (victim_id > 0) {
            state.bumpCooldownVictim = static_cast<uint32_t>(victim_id);
        } else {
            // An unavailable victim has no arena car. Clear the pair gate.
            state.bumpCooldownTimer = 0.0f;
        }
    }

    // A recorded extra hit at the seed suppresses the first extra impulse.
    // A fresh arena is at tick 0.
    const bool suppress_extra_hit = flag(kCarSuppressExtraHit);
    state.lastExtraHitTick = suppress_extra_hit ? 0ULL : ~0ULL;
    // Match the shared seed. Do not let the compat adapter guess another hit.
    state.hasLastExtraHitTick = true;

    state.isDemoed = flag(kCarIsDemoed);
    state.demoRespawnTimer = in.demo_respawn_timer;

    state.isOnGround = flag(kCarIsOnGround);
    for (size_t wheel = 0; wheel < 4; ++wheel) {
        state.wheelsWithContact[wheel] = in.wheel_has_contact[wheel] != 0;
        state.wheelContactNormals[wheel] = in.wheel_contact_normal[wheel];
    }
    // The wire always carries the recorded contact set for all four wheels.
    // Four false bits are a known empty set, not missing evidence. Mark the
    // set as authoritative so RocketGPU does not infer prior contacts from the
    // seed pose.
    state.hasWheelContactNormals = true;

    state.hasWorldContact = flag(kCarHasWorldContact);
    state.worldContactNormal =
        state.hasWorldContact ? in.world_contact_normal : Vec3(0.0f, 0.0f, 0.0f);

    car.SetStateV3(state);
}

void ApplySeedBall(Arena& arena, const WireSeedBall& in) {
    if ((in.flags & ~kKnownBallFlags) != 0) {
        throw std::invalid_argument("seed ball has unknown flag bits");
    }
    RequireFinite(in.pos, "seed ball pos");
    RequireFinite(in.forward, "seed ball forward");
    RequireFinite(in.right, "seed ball right");
    RequireFinite(in.up, "seed ball up");
    RequireFinite(in.vel, "seed ball vel");
    RequireFinite(in.ang_vel, "seed ball ang vel");
    if ((in.flags & kBallHasInvInertia) != 0) {
        for (const Vec3& row : in.inv_inertia_rows) {
            RequireFinite(row, "seed ball inverse inertia row");
        }
    }

    BallStateCompat ball;
    ball.pos = in.pos;
    ball.rotMat.forward = in.forward;
    ball.rotMat.right = in.right;
    ball.rotMat.up = in.up;
    ball.vel = in.vel;
    ball.angVel = in.ang_vel;
    ball.tickCountSinceUpdate = 0;
    arena.ball->SetState(ball);

    if ((in.flags & kBallHasSleep) == 0) {
        return;
    }
    RequireFinite(in.deactivation_time, "seed ball deactivation time");
    if (in.deactivation_time < 0.0f) {
        throw std::invalid_argument("seed ball deactivation time is negative");
    }
    if (in.activation_state < 1 || in.activation_state > 3) {
        throw std::invalid_argument("seed ball activation state must be 1, 2, or 3");
    }

    // RocketGPU represents Bullet sleep with `sleeping`. Value 1 is asleep.
    // Value 0 is awake. RocketGPU has no separate wants-deactivation value,
    // so state 3 stays awake here. The v12 deactivation timer is restored.
    const uint32_t sleeping = in.activation_state == 2 ? 1u : 0u;
    std::map<std::string, std::vector<uint8_t>> fields;
    std::vector<uint8_t> sleeping_bytes(sizeof(sleeping));
    std::memcpy(sleeping_bytes.data(), &sleeping, sizeof(sleeping));
    std::vector<uint8_t> timer_bytes(sizeof(in.deactivation_time));
    std::memcpy(timer_bytes.data(), &in.deactivation_time, sizeof(in.deactivation_time));
    fields.emplace("ball_states.sleeping", std::move(sleeping_bytes));
    fields.emplace("ball_states.deactivation_time", std::move(timer_bytes));
    arena.SetFullState(fields);
}

void ApplyPads(Arena& arena, const std::vector<WirePad>& pads) {
    if (pads.empty()) {
        return;
    }
    const std::vector<rc::BoostPad*>& pad_objects = arena.GetBoostPads();
    std::vector<rg::BoostPadState> states = arena.GetBoostPadStates();
    std::vector<uint8_t> used(states.size(), 0);
    constexpr float tolerance_sq = kPadMatchToleranceUu * kPadMatchToleranceUu;

    for (const WirePad& pad : pads) {
        RequireFinite(pad.pos, "pad position");
        RequireFinite(pad.cooldown, "pad cooldown");
        if (pad.cooldown < 0.0f) {
            throw std::invalid_argument("pad cooldown is negative");
        }

        int best = -1;
        float best_distance_sq = tolerance_sq;
        bool tied = false;
        for (size_t i = 0; i < pad_objects.size(); ++i) {
            const Vec3 position = pad_objects[i]->GetPos();
            const float dx = position.x - pad.pos.x;
            const float dy = position.y - pad.pos.y;
            const float distance_sq = dx * dx + dy * dy;
            if (distance_sq < best_distance_sq) {
                best_distance_sq = distance_sq;
                best = static_cast<int>(i);
                tied = false;
            } else if (distance_sq == best_distance_sq) {
                tied = true;
            }
        }
        if (best < 0 || tied) {
            throw std::invalid_argument("pad position does not match one Soccar pad");
        }
        const int state_index = pad_objects[static_cast<size_t>(best)]->GetPadStateIndex();
        if (state_index < 0 || static_cast<size_t>(state_index) >= states.size()) {
            throw std::runtime_error("pad state index is out of range");
        }
        if (used[static_cast<size_t>(state_index)] != 0) {
            throw std::invalid_argument("pad position is repeated");
        }
        used[static_cast<size_t>(state_index)] = 1;
        states[static_cast<size_t>(state_index)].cooldown = pad.cooldown;
        states[static_cast<size_t>(state_index)].is_active = pad.cooldown > 0.0f ? 0 : 1;
    }
    arena.SetBoostPadStates(states);
}

// Keep the internal fraction when it matches the public boost value. Update
// both fields without replacing the car state or its contacts.
void ApplyBoostCredits(Arena& arena, const std::vector<WireCredit>& credits,
                       bool before_step, const std::vector<int>& original_to_arena) {
    if (std::none_of(credits.begin(), credits.end(), [before_step](const WireCredit& credit) {
            return (credit.before_step != 0) == before_step;
        })) {
        return;
    }

    std::map<std::string, std::vector<uint8_t>> state = arena.GetFullState({"car_states"});
    const auto boost_it = state.find("car_states.boost");
    const auto amount_it = state.find("car_states.boost_amount");
    if (boost_it == state.end() || amount_it == state.end()) {
        throw std::runtime_error("RocketGPU car boost fields are not available");
    }
    std::vector<uint8_t>& boost = boost_it->second;
    std::vector<uint8_t>& amount = amount_it->second;
    if (boost.size() % sizeof(float) != 0 || amount.size() != boost.size()) {
        throw std::runtime_error("RocketGPU car boost fields have an unexpected size");
    }

    const size_t slots = boost.size() / sizeof(float);
    for (const WireCredit& credit : credits) {
        if ((credit.before_step != 0) != before_step) {
            continue;
        }
        const size_t arena_index = static_cast<size_t>(original_to_arena[credit.slot]);
        if (arena_index >= slots) {
            throw std::runtime_error("credit slot is outside the car boost fields");
        }
        const size_t offset = arena_index * sizeof(float);
        float current = 0.0f;
        float fraction = 0.0f;
        std::memcpy(&current, boost.data() + offset, sizeof(current));
        std::memcpy(&fraction, amount.data() + offset, sizeof(fraction));
        if (fraction * 100.0f != current) {
            fraction = current / 100.0f;
        }
        fraction = std::min(fraction + credit.amount, 1.0f);
        const float updated = fraction * 100.0f;
        std::memcpy(boost.data() + offset, &updated, sizeof(updated));
        std::memcpy(amount.data() + offset, &fraction, sizeof(fraction));
    }

    std::map<std::string, std::vector<uint8_t>> patch;
    patch.emplace("car_states.boost", std::move(boost));
    patch.emplace("car_states.boost_amount", std::move(amount));
    arena.SetFullState(patch);
}

std::vector<FrameBody> CollectFrame(const Arena& arena, size_t car_count) {
    std::vector<FrameBody> bodies;
    bodies.reserve(car_count + 1);
    for (size_t i = 0; i < car_count; ++i) {
        FrameBody body;
        FillCar(body, arena.cars[i]->GetStateV3());
        bodies.push_back(body);
    }
    FrameBody ball;
    FillPhys(ball, arena.ball->GetState());
    bodies.push_back(ball);
    return bodies;
}

void ApplyInvInertia(Arena& arena, const std::vector<WireSeedCar>& cars,
                     const WireSeedBall& ball) {
    const size_t capacity = arena.sim().car_capacity();
    std::map<std::string, std::vector<uint8_t>> fields;

    bool any_car = false;
    for (const WireSeedCar& car : cars) {
        any_car = any_car || (car.flags & kCarHasInvInertia) != 0;
    }
    if (any_car) {
        // The arena is fresh. AddCar gives the k-th available car internal
        // slot k. The dev schema names all car_capacity slots.
        std::vector<uint8_t> rows(capacity * kInvInertiaBytes, 0);
        std::vector<uint8_t> valid(capacity, 0);
        for (size_t i = 0; i < cars.size(); ++i) {
            if ((cars[i].flags & kCarHasInvInertia) == 0) {
                continue;
            }
            if (i >= capacity) {
                throw std::runtime_error("car inverse inertia slot is out of range");
            }
            std::memcpy(rows.data() + i * kInvInertiaBytes,
                        cars[i].inv_inertia_rows.data(), kInvInertiaBytes);
            valid[i] = 1;
        }
        fields.emplace("car_states.restored_inv_inertia_bt", std::move(rows));
        fields.emplace("car_states.restored_inv_inertia_valid", std::move(valid));
    }

    if ((ball.flags & kBallHasInvInertia) != 0) {
        std::vector<uint8_t> rows(kInvInertiaBytes, 0);
        std::memcpy(rows.data(), ball.inv_inertia_rows.data(), kInvInertiaBytes);
        uint32_t valid = 1;
        std::vector<uint8_t> valid_bytes(kBallInvInertiaValidBytes, 0);
        std::memcpy(valid_bytes.data(), &valid, sizeof(valid));
        fields.emplace("ball_states.restored_inv_inertia_bt", std::move(rows));
        fields.emplace("ball_states.restored_inv_inertia_valid", std::move(valid_bytes));
    }

    if (!fields.empty()) {
        arena.SetFullState(fields);
    }
}

bool HandleWindow(const Setup& setup, WindowRequest&& request) {
    if (request.car_count != setup.bodies.size()) {
        return WriteWindowError(request.window_id, request.car_count,
                                "request car count does not match the worker roster");
    }

    std::vector<int> available_slots;
    std::vector<int32_t> slot_to_compat_id(request.car_count, -1);
    for (size_t slot = 0; slot < request.car_count; ++slot) {
        if ((request.car_mask & (1u << slot)) != 0) {
            slot_to_compat_id[slot] = static_cast<int32_t>(available_slots.size() + 1);
            available_slots.push_back(static_cast<int>(slot));
        }
    }
    if (available_slots.size() != request.cars.size()) {
        return WriteWindowError(request.window_id, request.car_count,
                                "seed car count does not match the car mask");
    }
    std::vector<int> original_to_arena(request.car_count, -1);
    for (size_t arena_index = 0; arena_index < available_slots.size(); ++arena_index) {
        original_to_arena[static_cast<size_t>(available_slots[arena_index])] =
            static_cast<int>(arena_index);
    }
    for (const auto& credits : request.credits) {
        for (const WireCredit& credit : credits) {
            if (credit.slot >= request.car_count ||
                original_to_arena[static_cast<size_t>(credit.slot)] < 0) {
                return WriteWindowError(request.window_id, request.car_count,
                                        "credit slot is not a live car");
            }
            if (credit.before_step > 1) {
                return WriteWindowError(request.window_id, request.car_count,
                                        "credit before_step flag is not 0 or 1");
            }
            if (!(credit.amount > 0.0f && credit.amount <= 1.0f)) {
                return WriteWindowError(request.window_id, request.car_count,
                                        "credit amount is outside 0 < amount <= 1");
            }
        }
    }

    std::unique_ptr<Arena> arena;
    try {
        for (size_t i = 0; i < request.controls.size(); ++i) {
            ValidateControls(request.controls[i], i);
        }
        arena = MakeArena(setup, available_slots, request.use_recorded_pads);
        for (size_t i = 0; i < request.cars.size(); ++i) {
            ApplySeedCar(*arena->cars[i], request.cars[i], request.car_count,
                         static_cast<size_t>(available_slots[i]), slot_to_compat_id);
        }
        ApplySeedBall(*arena, request.ball);
        ApplyInvInertia(*arena, request.cars, request.ball);
        if (!request.use_recorded_pads) {
            ApplyPads(*arena, request.pads);
        }
    } catch (const std::exception& error) {
        return WriteWindowError(request.window_id, request.car_count, error.what());
    }

    if (!WriteWindowResponse(request.window_id, 0, request.car_count,
                             request.target_count + 1, std::string())) {
        return false;
    }

    const size_t car_count = available_slots.size();
    if (!WriteFrame(0, CollectFrame(*arena, car_count))) {
        return false;
    }

    for (uint32_t target = 0; target < request.target_count; ++target) {
        const size_t base = static_cast<size_t>(target) * car_count;
        for (size_t car = 0; car < car_count; ++car) {
            arena->cars[car]->SetControls(ToControls(request.controls[base + car]));
        }
        try {
            if (request.use_recorded_pads) {
                ApplyBoostCredits(*arena, request.credits[target], true, original_to_arena);
            }
            arena->Step(1);
            if (request.use_recorded_pads) {
                ApplyBoostCredits(*arena, request.credits[target], false, original_to_arena);
            }
        } catch (const std::exception& error) {
            return WriteFrameError(target + 1, error.what());
        }
        if (!WriteFrame(target + 1, CollectFrame(*arena, car_count))) {
            return false;
        }
    }
    return true;
}

bool RunLoop(const Setup& setup) {
    for (;;) {
        uint32_t magic = 0;
        {
            // Read the first byte alone so a clean EOF is distinct from a
            // partial magic.
            char first_char = 0;
            if (!std::cin.get(first_char)) {
                if (std::cin.eof()) {
                    return true;
                }
                std::cerr << "rg_rlpr_worker: request read failed\n";
                return false;
            }
            const uint8_t first = static_cast<uint8_t>(first_char);
            uint8_t rest[3];
            if (std::cin.read(reinterpret_cast<char*>(rest), 3).gcount() != 3) {
                std::cerr << "rg_rlpr_worker: request magic is incomplete\n";
                return false;
            }
            magic = static_cast<uint32_t>(first) | (static_cast<uint32_t>(rest[0]) << 8) |
                    (static_cast<uint32_t>(rest[1]) << 16) |
                    (static_cast<uint32_t>(rest[2]) << 24);
        }

        if (magic == kShutdownRequestMagic) {
            uint8_t version_bytes[2];
            if (std::cin.read(reinterpret_cast<char*>(version_bytes), 2).gcount() != 2) {
                std::cerr << "rg_rlpr_worker: shutdown header is incomplete\n";
                return false;
            }
            const uint16_t version = static_cast<uint16_t>(version_bytes[0]) |
                                     (static_cast<uint16_t>(version_bytes[1]) << 8);
            if (version != kProtocolVersion) {
                std::cerr << "rg_rlpr_worker: shutdown version mismatch\n";
                return false;
            }
            return WriteShutdownResponse();
        }
        if (magic != kWindowRequestMagic) {
            std::cerr << "rg_rlpr_worker: unknown request magic\n";
            return false;
        }

        BinaryReader reader;
        WindowRequest request;
        if (!ReadWindowRequest(reader, request)) {
            return false;
        }
        if (!HandleWindow(setup, std::move(request))) {
            return false;
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    // A closed reader pipe must return a write error, not raise SIGPIPE.
    std::signal(SIGPIPE, SIG_IGN);
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    Setup setup;
    try {
        setup = ParseArgs(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "rg_rlpr_worker: " << error.what() << '\n';
        PrintUsage(argv[0]);
        return 2;
    }

    try {
        if (!std::filesystem::is_directory(setup.mesh_dir)) {
            throw std::invalid_argument("mesh directory does not exist: " + setup.mesh_dir);
        }
        if (setenv("ROCKETGPU_COLLISION_MESH_DIR", setup.mesh_dir.c_str(), 1) != 0) {
            throw std::runtime_error("cannot set ROCKETGPU_COLLISION_MESH_DIR");
        }
        // Load the Soccar meshes once for this process. Each window builds a
        // fresh arena below.
        std::vector<int> all_slots;
        all_slots.reserve(setup.bodies.size());
        for (size_t slot = 0; slot < setup.bodies.size(); ++slot) {
            all_slots.push_back(static_cast<int>(slot));
        }
        (void)MakeArena(setup, all_slots);
    } catch (const std::exception& error) {
        WriteReady(static_cast<uint16_t>(setup.bodies.size()), 1, error.what());
        std::cerr << "rg_rlpr_worker: initialization failed: " << error.what() << '\n';
        return 1;
    }

    if (!WriteReady(static_cast<uint16_t>(setup.bodies.size()), 0, std::string())) {
        return 1;
    }
    return RunLoop(setup) ? 0 : 1;
}
