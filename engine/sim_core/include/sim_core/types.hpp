#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <string>

namespace sim_core {

using SimTimeUs = int64_t;
using EntityId = uint64_t;
using TrackId = uint64_t;

inline constexpr SimTimeUs kBaseStepUs = 10'000;   // 10 ms (100 Hz)
inline constexpr SimTimeUs kSubStepUs = 1'000;     // 1 ms (1000 Hz)
inline constexpr int kSubStepsPerBase = static_cast<int>(kBaseStepUs / kSubStepUs);
inline constexpr double kGravity = 9.80665;
inline constexpr double kPi = 3.14159265358979323846;

using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;  // BODY(FLU) -> ENU, always normalized

struct TransformENU {
    Vec3 pos{Vec3::Zero()};
    Vec3 vel{Vec3::Zero()};
    Vec3 acc{Vec3::Zero()};
    Quat orientation{Quat::Identity()};
};

struct LlaCoord {
    double lat_deg{0.0};
    double lon_deg{0.0};
    double alt_m{0.0};  // WGS84 ellipsoidal height in meters
};

struct HprDeg {
    double heading_deg{0.0};  // CW from North: 0=+North(+Y), 90=+East(+X)
    double pitch_deg{0.0};    // +Nose up
    double roll_deg{0.0};     // +Right wing down
};

struct MeshAxisFix {
    double heading_offset_deg{0.0};
    double pitch_offset_deg{0.0};
    double roll_offset_deg{0.0};
    double scale{1.0};
    double min_pixel_size{48.0};
};

enum class LandCover : uint8_t {
    OPEN_PLAIN = 0,
    MOUNTAIN_FOREST = 1,
    WATER_SEA = 2,
    URBAN = 3,
    RUNWAY = 4
};

enum class RayMedium : uint8_t {
    SKY = 0,
    TERRAIN = 1,
    BUILDING = 2,
    WATER = 3
};

enum class DamageLevel : uint8_t {
    L0_NONE = 0,
    L1_DEGRADED = 1,
    L2_MISSION_KILL = 2,
    L3_CATASTROPHIC_KILL = 3
};

enum class DetailLevel : uint8_t {
    FULL = 0,
    FAST = 1,
    HEADLESS = 2
};

enum class ObservedBdaState : uint8_t {
    ALIVE = 0,
    POSSIBLY_NEUTRALIZED = 1,
    CONFIRMED_NEUTRALIZED = 2
};

enum class EffectType : uint8_t {
    THERMAL_DEPOSIT = 0,
    EM_EXPOSURE = 1,
    KINETIC_IMPACT = 2,
    CAPTURE_CONSTRAINT = 3,
    CUSTOM = 255
};

inline std::string to_string(LandCover lc) {
    switch (lc) {
        case LandCover::OPEN_PLAIN: return "OPEN_PLAIN";
        case LandCover::MOUNTAIN_FOREST: return "MOUNTAIN_FOREST";
        case LandCover::WATER_SEA: return "WATER_SEA";
        case LandCover::URBAN: return "URBAN";
        case LandCover::RUNWAY: return "RUNWAY";
    }
    return "OPEN_PLAIN";
}

inline std::string to_string(RayMedium m) {
    switch (m) {
        case RayMedium::SKY: return "SKY";
        case RayMedium::TERRAIN: return "TERRAIN";
        case RayMedium::BUILDING: return "BUILDING";
        case RayMedium::WATER: return "WATER";
    }
    return "SKY";
}

inline std::string to_string(DamageLevel d) {
    switch (d) {
        case DamageLevel::L0_NONE: return "L0_NONE";
        case DamageLevel::L1_DEGRADED: return "L1_DEGRADED";
        case DamageLevel::L2_MISSION_KILL: return "L2_MISSION_KILL";
        case DamageLevel::L3_CATASTROPHIC_KILL: return "L3_CATASTROPHIC_KILL";
    }
    return "L0_NONE";
}

inline std::string to_string(DetailLevel d) {
    switch (d) {
        case DetailLevel::FULL: return "FULL";
        case DetailLevel::FAST: return "FAST";
        case DetailLevel::HEADLESS: return "HEADLESS";
    }
    return "FULL";
}

inline std::string to_string(ObservedBdaState b) {
    switch (b) {
        case ObservedBdaState::ALIVE: return "ALIVE";
        case ObservedBdaState::POSSIBLY_NEUTRALIZED: return "POSSIBLY_NEUTRALIZED";
        case ObservedBdaState::CONFIRMED_NEUTRALIZED: return "CONFIRMED_NEUTRALIZED";
    }
    return "ALIVE";
}

inline std::string to_string(EffectType e) {
    switch (e) {
        case EffectType::THERMAL_DEPOSIT: return "THERMAL_DEPOSIT";
        case EffectType::EM_EXPOSURE: return "EM_EXPOSURE";
        case EffectType::KINETIC_IMPACT: return "KINETIC_IMPACT";
        case EffectType::CAPTURE_CONSTRAINT: return "CAPTURE_CONSTRAINT";
        case EffectType::CUSTOM: return "CUSTOM";
    }
    return "CUSTOM";
}

inline LandCover parse_land_cover(const std::string& s) {
    if (s == "MOUNTAIN_FOREST") return LandCover::MOUNTAIN_FOREST;
    if (s == "WATER_SEA") return LandCover::WATER_SEA;
    if (s == "URBAN") return LandCover::URBAN;
    if (s == "RUNWAY") return LandCover::RUNWAY;
    return LandCover::OPEN_PLAIN;
}

inline DetailLevel parse_detail_level(const std::string& s) {
    if (s == "FAST") return DetailLevel::FAST;
    if (s == "HEADLESS") return DetailLevel::HEADLESS;
    return DetailLevel::FULL;
}

inline double deg_to_rad(double deg) { return deg * (kPi / 180.0); }
inline double rad_to_deg(double rad) { return rad * (180.0 / kPi); }

inline double us_to_sec(SimTimeUs us) { return static_cast<double>(us) * 1e-6; }
inline SimTimeUs sec_to_us(double s) { return static_cast<SimTimeUs>(s * 1e6 + (s >= 0.0 ? 0.5 : -0.5)); }

struct Aabb {
    Vec3 min{Vec3::Zero()};
    Vec3 max{Vec3::Zero()};
};

struct EnvironmentState {
    Vec3 wind_enu_mps{Vec3::Zero()};
    double visibility_km{12.0};
    double ambient_temp_c{20.0};
    bool is_daytime{true};
    double clutter_scale{1.0};
};

}  // namespace sim_core
