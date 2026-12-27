#pragma once

#include "sim_core/decision.hpp"
#include "sim_core/external_adapter.hpp"
#include "sim_core/spatial_world.hpp"
#include "sim_core/telemetry.hpp"

#include <cstdint>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

namespace sim_integration {

struct ExternalEntityInjection {
    sim_core::EntityId entity_id{0};
    std::string name;
    std::string role{"uav"};
    std::string faction{"red"};
    sim_core::Vec3 enu_pos{sim_core::Vec3::Zero()};
    sim_core::Vec3 enu_vel{sim_core::Vec3::Zero()};
};

// Loopback adapter for testing external entity injection & outbound event verification.
class InMemoryLoopbackAdapter : public sim_core::IExternalAdapter {
public:
    std::string adapter_name() const override { return "in_memory_loopback"; }

    void queue_entity_update(ExternalEntityInjection upd);
    void poll_inputs(sim_core::SimTimeUs t_us, sim_core::EntityManager& entities,
                     sim_core::EventBus& events) override;
    void publish_frame(const sim_core::TelemetryFrame& frame) override;
    void publish_event(const sim_core::SimEvent& ev) override;

    size_t published_frame_count() const { return published_frames_.size(); }
    size_t published_event_count() const { return published_events_.size(); }
    const std::vector<sim_core::SimEvent>& published_events() const { return published_events_; }

private:
    std::mutex mtx_;
    std::queue<ExternalEntityInjection> inbound_;
    std::vector<sim_core::TelemetryFrame> published_frames_;
    std::vector<sim_core::SimEvent> published_events_;
};

// Cross-platform IEEE 1278.1 DIS PDU binary codec (big-endian network byte order).
struct DisEntityStatePdu {
    uint8_t protocol_version{7};
    uint8_t pdu_type{1};  // Entity State PDU
    uint16_t site_id{1};
    uint16_t app_id{1};
    uint16_t entity_id{1};
    uint32_t timestamp{0};
    double ecef_x{0.0};
    double ecef_y{0.0};
    double ecef_z{0.0};
    float vel_x{0.0f};
    float vel_y{0.0f};
    float vel_z{0.0f};
};

struct DisFirePdu {
    uint8_t protocol_version{7};
    uint8_t pdu_type{2};
    uint16_t firing_entity_id{1};
    uint16_t target_entity_id{2};
    uint16_t munition_id{100};
    uint32_t timestamp{0};
    double ecef_x{0.0};
    double ecef_y{0.0};
    double ecef_z{0.0};
};

struct DisDetonationPdu {
    uint8_t protocol_version{7};
    uint8_t pdu_type{3};
    uint16_t firing_entity_id{1};
    uint16_t target_entity_id{2};
    uint16_t munition_id{100};
    uint32_t timestamp{0};
    double ecef_x{0.0};
    double ecef_y{0.0};
    double ecef_z{0.0};
    uint8_t detonation_result{1};
};

class DisCodec {
public:
    static std::vector<uint8_t> encode_entity_state(const DisEntityStatePdu& pdu);
    static bool decode_entity_state(const std::vector<uint8_t>& buf, DisEntityStatePdu& out);

    static std::vector<uint8_t> encode_fire(const DisFirePdu& pdu);
    static bool decode_fire(const std::vector<uint8_t>& buf, DisFirePdu& out);

    static std::vector<uint8_t> encode_detonation(const DisDetonationPdu& pdu);
    static bool decode_detonation(const std::vector<uint8_t>& buf, DisDetonationPdu& out);
};

// JSON bridge envelope matching contracts/external_bridge.proto for RPC/WS external systems.
struct BridgeCommandInject {
    sim_core::SimTimeUs sim_time_us{0};
    int64_t scenario_epoch_utc_ms{0};
    std::string command_type;
    sim_core::EntityId defender_entity_id{0};
    std::string effector_id;
    sim_core::TrackId target_track_id{0};
    nlohmann::json payload = nlohmann::json::object();
};

class BridgeJsonCodec {
public:
    static int64_t parse_iso_utc_ms(const std::string& epoch_utc);
    static nlohmann::json encode_timestamp(const std::string& epoch_utc, sim_core::SimTimeUs sim_time_us);

    static nlohmann::json encode_entity_state(const sim_core::EntityPoseSample& sample,
                                              const std::string& epoch_utc,
                                              sim_core::SimTimeUs sim_time_us);
    static nlohmann::json encode_track_report(const sim_core::TrackState& track,
                                              const sim_core::ISpatialWorld& world,
                                              const std::string& epoch_utc,
                                              sim_core::SimTimeUs sim_time_us);
    static nlohmann::json encode_damage_event(const sim_core::SimEvent& ev,
                                              const std::string& epoch_utc);

    static nlohmann::json encode_command_inject(const BridgeCommandInject& cmd);
    static bool decode_command_inject(const nlohmann::json& j, BridgeCommandInject& out);

    static nlohmann::json encode_decision_request(const sim_core::DecisionContext& ctx,
                                                  const sim_core::ISpatialWorld& world,
                                                  const std::string& epoch_utc);
    static std::vector<sim_core::EngagementOrder> decode_decision_response(const nlohmann::json& j);
};

}  // namespace sim_integration
