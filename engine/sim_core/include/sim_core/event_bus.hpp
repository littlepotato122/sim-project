#pragma once

#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace sim_core {

struct InteractionPacket {
    SimTimeUs timestamp_us{0};
    EntityId effector_entity_id{0};
    std::string effector_id;
    EntityId target_entity_id{0};
    uint64_t seq{0};
    EffectType effect_type{EffectType::CUSTOM};
    std::string component_id;
    Vec3 hit_point_body{Vec3::Zero()};
    double miss_distance_m{-1.0};
    nlohmann::json payload = nlohmann::json::object();
};

struct SimEvent {
    SimTimeUs timestamp_us{0};
    std::string category;  // DETECT, TRACK_LOCK, TRACK_BREAK, BDA_UPDATE, LAUNCH, DETONATION, DAMAGE, KILL, INFO
    EntityId actor_id{0};
    EntityId target_id{0};
    std::string message;
    nlohmann::json data = nlohmann::json::object();
};

struct VisualPrimitive {
    std::string kind;  // RADAR_CONE, EO_LOCK, LASER_BEAM, RF_RING, DETONATION, MISS_MARKER
    EntityId source_id{0};
    EntityId target_id{0};
    Vec3 origin_enu{Vec3::Zero()};
    Vec3 target_enu{Vec3::Zero()};
    double radius_m{0.0};
    double azimuth_deg{0.0};
    double half_angle_deg{15.0};
    std::string color_hex{"#00e5ff"};
    std::string label;
};

class InteractionBus {
public:
    void push(InteractionPacket pkt) {
        pkt.seq = next_seq_++;
        packets_.push_back(std::move(pkt));
    }

    // Deliver deterministically sorted by (timestamp_us, effector_entity_id, target_entity_id, seq)
    std::vector<InteractionPacket> drain_sorted() {
        std::sort(packets_.begin(), packets_.end(),
                  [](const InteractionPacket& a, const InteractionPacket& b) {
                      if (a.timestamp_us != b.timestamp_us) return a.timestamp_us < b.timestamp_us;
                      if (a.effector_entity_id != b.effector_entity_id) {
                          return a.effector_entity_id < b.effector_entity_id;
                      }
                      if (a.target_entity_id != b.target_entity_id) {
                          return a.target_entity_id < b.target_entity_id;
                      }
                      return a.seq < b.seq;
                  });
        std::vector<InteractionPacket> out;
        out.swap(packets_);
        return out;
    }

    void clear() {
        packets_.clear();
        next_seq_ = 1;
    }

private:
    std::vector<InteractionPacket> packets_;
    uint64_t next_seq_{1};
};

class EventBus {
public:
    void emit(SimEvent ev) { events_.push_back(std::move(ev)); }

    const std::vector<SimEvent>& recent() const { return events_; }

    std::vector<SimEvent> drain() {
        std::vector<SimEvent> out;
        out.swap(events_);
        return out;
    }

    void clear() { events_.clear(); }

private:
    std::vector<SimEvent> events_;
};

}  // namespace sim_core
