#pragma once

#include "sim_core/entity.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace sim_core {

struct TrackState {
    TrackId track_id{0};
    EntityId sensor_entity_id{0};
    std::string sensor_type;  // radar, eoir
    EntityId associated_entity_id{0};  // Used internally for track association; decision maker should not read truth
    bool confirmed{false};
    bool locked{false};

    Vec3 pos_enu{Vec3::Zero()};
    Vec3 vel_enu{Vec3::Zero()};
    double pos_std_m{15.0};
    double ang_jitter_rad{0.0005};
    double snr_db{0.0};
    double detection_prob{0.0};
    double identification_prob{0.0};

    RayMedium background_medium{RayMedium::SKY};
    double background_clutter{0.0};
    SimTimeUs last_update_us{0};
    SimTimeUs last_seen_us{0};
    int hits_in_window{0};
    int misses_consecutive{0};

    ObservedBdaState observed_bda{ObservedBdaState::ALIVE};
    std::string bda_reason;
};

struct EffectorStatus {
    std::string effector_id;
    std::string effector_type;  // micro_missile, laser_hel, rf_jammer, ...
    int priority{1};
    double min_range_m{20.0};
    double max_range_m{2500.0};
    int ammo_remaining{0};     // -1 means unlimited (directed energy / EW)
    int active_engagements{0};
    int max_channels{1};
    bool ready{true};
    double cooldown_remaining_s{0.0};
    std::vector<TrackId> assigned_tracks;
};

struct RoePolicy {
    std::vector<std::string> weapon_priority;  // Ordered effector_type preference
    bool use_observed_bda{true};               // Default: stop firing based on sensor-observed BDA
    int max_salvo_per_target{2};
    double reengage_cooldown_s{2.0};
    double bda_loss_confirm_s{1.5};
    bool hold_fire{false};
    double protected_radius_m{200.0};
    Vec3 protected_center_enu{Vec3::Zero()};
    std::vector<std::string> enabled_effectors;  // Empty = all enabled
};

struct DecisionContext {
    SimTimeUs sim_time_us{0};
    EntityId defender_id{0};
    Vec3 defender_pos_enu{Vec3::Zero()};
    std::vector<TrackState> perceived_tracks;  // Only sensor-observed multi-target tracks
    std::vector<EffectorStatus> effectors;
    RoePolicy roe;
};

// Pluggable decision interface: RuleBasedAssigner today, ONNX/RL/external AI policy tomorrow.
class IDecisionMaker {
public:
    virtual ~IDecisionMaker() = default;
    virtual std::string type_name() const = 0;
    virtual std::vector<EngagementOrder> decide(const DecisionContext& ctx) = 0;
    virtual void notify_engagement_event(TrackId track_id, const std::string& effector_id,
                                         SimTimeUs t_us, const std::string& event_type) {
        (void)track_id; (void)effector_id; (void)t_us; (void)event_type;
    }
};

}  // namespace sim_core
