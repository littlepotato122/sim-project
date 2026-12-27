#pragma once

#include "sim_core/coordinates.hpp"
#include "sim_core/entity.hpp"
#include "sim_core/event_bus.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <cstdint>
#include <string>
#include <vector>

namespace sim_core {

struct EntityPoseSample {
    EntityId id{0};
    std::string name;
    std::string role;
    std::string faction;
    std::string model_id;
    std::string glb_asset;
    MeshAxisFix mesh_axis_fix;
    LlaCoord lla;
    Vec3 enu_pos{Vec3::Zero()};
    Vec3 vel_enu{Vec3::Zero()};
    HprDeg hpr_deg;
    Quat orientation{Quat::Identity()};
    DamageLevel damage_level{DamageLevel::L0_NONE};
    std::string state_tag;
    bool alive{true};
    nlohmann::json components_health = nlohmann::json::object();
};

struct TelemetryFrame {
    std::string scenario_epoch_utc{"2026-01-01T00:00:00Z"};
    SimTimeUs sim_time_us{0};
    double time_scale{1.0};
    DetailLevel detail_level{DetailLevel::FULL};
    bool finished{false};
    std::string finish_reason;
    std::vector<EntityPoseSample> entities;
    std::vector<VisualPrimitive> visuals;  // Automatically cleared in FAST mode
    std::vector<SimEvent> events;
    nlohmann::json hud_stats = nlohmann::json::object();

    nlohmann::json to_json() const;
};

struct CzmlSampleRecord {
    SimTimeUs sim_time_us{0};
    std::vector<EntityPoseSample> entities;
    std::vector<VisualPrimitive> visuals;
    std::vector<SimEvent> events;
};

class CzmlExporter {
public:
    static nlohmann::json build_czml(
        const std::string& scenario_name,
        const std::string& epoch_utc_iso,
        SimTimeUs duration_us,
        const std::vector<CzmlSampleRecord>& samples,
        const nlohmann::json& map_metadata = nlohmann::json::object());

    static std::string format_utc_offset(const std::string& epoch_iso, SimTimeUs offset_us);
};

}  // namespace sim_core
