#include "sim_integration/adapters.hpp"

#include <cstdio>
#include <cstring>

namespace sim_integration {

namespace {

void write_u16_be(std::vector<uint8_t>& b, uint16_t v) {
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    b.push_back(static_cast<uint8_t>(v & 0xFF));
}

void write_u32_be(std::vector<uint8_t>& b, uint32_t v) {
    for (int i = 24; i >= 0; i -= 8) b.push_back(static_cast<uint8_t>((v >> i) & 0xFF));
}

void write_u64_be(std::vector<uint8_t>& b, uint64_t v) {
    for (int i = 56; i >= 0; i -= 8) b.push_back(static_cast<uint8_t>((v >> i) & 0xFF));
}

void write_f32_be(std::vector<uint8_t>& b, float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u32_be(b, bits);
}

void write_f64_be(std::vector<uint8_t>& b, double v) {
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u64_be(b, bits);
}

uint16_t read_u16_be(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

uint32_t read_u32_be(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

uint64_t read_u64_be(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
    return v;
}

float read_f32_be(const uint8_t* p) {
    const uint32_t bits = read_u32_be(p);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

double read_f64_be(const uint8_t* p) {
    const uint64_t bits = read_u64_be(p);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

}  // namespace

void InMemoryLoopbackAdapter::queue_entity_update(ExternalEntityInjection upd) {
    std::lock_guard<std::mutex> lock(mtx_);
    inbound_.push(std::move(upd));
}

void InMemoryLoopbackAdapter::poll_inputs(sim_core::SimTimeUs t_us,
                                          sim_core::EntityManager& entities,
                                          sim_core::EventBus& events) {
    std::lock_guard<std::mutex> lock(mtx_);
    while (!inbound_.empty()) {
        ExternalEntityInjection upd = std::move(inbound_.front());
        inbound_.pop();
        sim_core::Entity& ent = entities.upsert_external_entity(
            upd.entity_id, upd.name, upd.role, upd.faction);
        ent.transform.pos = upd.enu_pos;
        ent.transform.vel = upd.enu_vel;
        ent.prev_transform = ent.transform;
        events.emit(sim_core::SimEvent{
            t_us, "INFO", ent.id, 0,
            "外部适配器注入/更新实体: " + ent.name,
            {{"external", true}}
        });
    }
}

void InMemoryLoopbackAdapter::publish_frame(const sim_core::TelemetryFrame& frame) {
    std::lock_guard<std::mutex> lock(mtx_);
    published_frames_.push_back(frame);
}

void InMemoryLoopbackAdapter::publish_event(const sim_core::SimEvent& ev) {
    std::lock_guard<std::mutex> lock(mtx_);
    published_events_.push_back(ev);
}

std::vector<uint8_t> DisCodec::encode_entity_state(const DisEntityStatePdu& pdu) {
    std::vector<uint8_t> b;
    b.reserve(48);
    b.push_back(pdu.protocol_version);
    b.push_back(pdu.pdu_type);
    write_u16_be(b, pdu.site_id);
    write_u16_be(b, pdu.app_id);
    write_u16_be(b, pdu.entity_id);
    write_u32_be(b, pdu.timestamp);
    write_f64_be(b, pdu.ecef_x);
    write_f64_be(b, pdu.ecef_y);
    write_f64_be(b, pdu.ecef_z);
    write_f32_be(b, pdu.vel_x);
    write_f32_be(b, pdu.vel_y);
    write_f32_be(b, pdu.vel_z);
    return b;
}

bool DisCodec::decode_entity_state(const std::vector<uint8_t>& buf, DisEntityStatePdu& out) {
    if (buf.size() != 48 || buf[1] != 1) return false;
    out.protocol_version = buf[0];
    out.pdu_type = buf[1];
    out.site_id = read_u16_be(&buf[2]);
    out.app_id = read_u16_be(&buf[4]);
    out.entity_id = read_u16_be(&buf[6]);
    out.timestamp = read_u32_be(&buf[8]);
    out.ecef_x = read_f64_be(&buf[12]);
    out.ecef_y = read_f64_be(&buf[20]);
    out.ecef_z = read_f64_be(&buf[28]);
    out.vel_x = read_f32_be(&buf[36]);
    out.vel_y = read_f32_be(&buf[40]);
    out.vel_z = read_f32_be(&buf[44]);
    return true;
}

std::vector<uint8_t> DisCodec::encode_fire(const DisFirePdu& pdu) {
    std::vector<uint8_t> b;
    b.reserve(36);
    b.push_back(pdu.protocol_version);
    b.push_back(pdu.pdu_type);
    write_u16_be(b, pdu.firing_entity_id);
    write_u16_be(b, pdu.target_entity_id);
    write_u16_be(b, pdu.munition_id);
    write_u32_be(b, pdu.timestamp);
    write_f64_be(b, pdu.ecef_x);
    write_f64_be(b, pdu.ecef_y);
    write_f64_be(b, pdu.ecef_z);
    return b;
}

bool DisCodec::decode_fire(const std::vector<uint8_t>& buf, DisFirePdu& out) {
    if (buf.size() != 36 || buf[1] != 2) return false;
    out.protocol_version = buf[0];
    out.pdu_type = buf[1];
    out.firing_entity_id = read_u16_be(&buf[2]);
    out.target_entity_id = read_u16_be(&buf[4]);
    out.munition_id = read_u16_be(&buf[6]);
    out.timestamp = read_u32_be(&buf[8]);
    out.ecef_x = read_f64_be(&buf[12]);
    out.ecef_y = read_f64_be(&buf[20]);
    out.ecef_z = read_f64_be(&buf[28]);
    return true;
}

std::vector<uint8_t> DisCodec::encode_detonation(const DisDetonationPdu& pdu) {
    std::vector<uint8_t> b;
    b.reserve(37);
    b.push_back(pdu.protocol_version);
    b.push_back(pdu.pdu_type);
    write_u16_be(b, pdu.firing_entity_id);
    write_u16_be(b, pdu.target_entity_id);
    write_u16_be(b, pdu.munition_id);
    write_u32_be(b, pdu.timestamp);
    write_f64_be(b, pdu.ecef_x);
    write_f64_be(b, pdu.ecef_y);
    write_f64_be(b, pdu.ecef_z);
    b.push_back(pdu.detonation_result);
    return b;
}

bool DisCodec::decode_detonation(const std::vector<uint8_t>& buf, DisDetonationPdu& out) {
    if (buf.size() != 37 || buf[1] != 3) return false;
    out.protocol_version = buf[0];
    out.pdu_type = buf[1];
    out.firing_entity_id = read_u16_be(&buf[2]);
    out.target_entity_id = read_u16_be(&buf[4]);
    out.munition_id = read_u16_be(&buf[6]);
    out.timestamp = read_u32_be(&buf[8]);
    out.ecef_x = read_f64_be(&buf[12]);
    out.ecef_y = read_f64_be(&buf[20]);
    out.ecef_z = read_f64_be(&buf[28]);
    out.detonation_result = buf[36];
    return true;
}

namespace {

// Portable Howard Hinnant days-from-civil (no POSIX timegm dependency).
int64_t days_from_civil(int y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

int parse_damage_level_enum(const nlohmann::json& j) {
    if (j.is_number_integer()) {
        const int v = j.get<int>();
        return (v >= 0 && v <= 3) ? v : 0;
    }
    if (j.is_string()) {
        const std::string s = j.get<std::string>();
        if (s == "L1_DEGRADED" || s == "DAMAGE_L1_DEGRADED") return 1;
        if (s == "L2_MISSION_KILL" || s == "DAMAGE_L2_MISSION_KILL") return 2;
        if (s == "L3_CATASTROPHIC_KILL" || s == "DAMAGE_L3_CATASTROPHIC_KILL") return 3;
    }
    return 0;
}

sim_core::EngagementOrder::Action parse_order_action(const std::string& s) {
    if (s == "ENGAGE") return sim_core::EngagementOrder::Action::ENGAGE;
    if (s == "CEASE_FIRE") return sim_core::EngagementOrder::Action::CEASE_FIRE;
    if (s == "RE_ENGAGE") return sim_core::EngagementOrder::Action::RE_ENGAGE;
    return sim_core::EngagementOrder::Action::HOLD_FIRE;
}

}  // namespace

int64_t BridgeJsonCodec::parse_iso_utc_ms(const std::string& epoch_utc) {
    int y = 1970, mo = 1, d = 1, h = 0, mi = 0, s = 0, ms = 0;
    if (epoch_utc.size() >= 19) {
        std::sscanf(epoch_utc.c_str(), "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &s);
        const auto dot = epoch_utc.find('.', 19);
        if (dot != std::string::npos) {
            std::string frac = epoch_utc.substr(dot + 1, 3);
            while (frac.size() < 3) frac.push_back('0');
            std::sscanf(frac.c_str(), "%d", &ms);
        }
    }
    const int64_t days = days_from_civil(y, static_cast<unsigned>(mo), static_cast<unsigned>(d));
    const int64_t sec = days * 86400LL + static_cast<int64_t>(h) * 3600LL +
                        static_cast<int64_t>(mi) * 60LL + static_cast<int64_t>(s);
    return sec * 1000LL + ms;
}

nlohmann::json BridgeJsonCodec::encode_timestamp(const std::string& epoch_utc,
                                                 sim_core::SimTimeUs sim_time_us) {
    return {
        {"scenario_epoch_utc_ms", parse_iso_utc_ms(epoch_utc)},
        {"sim_time_us", sim_time_us}
    };
}

nlohmann::json BridgeJsonCodec::encode_entity_state(const sim_core::EntityPoseSample& sample,
                                                    const std::string& epoch_utc,
                                                    sim_core::SimTimeUs sim_time_us) {
    return {
        {"timestamp", encode_timestamp(epoch_utc, sim_time_us)},
        {"entity_id", sample.id},
        {"name", sample.name},
        {"role", sample.role},
        {"faction", sample.faction},
        {"model_id", sample.model_id},
        {"pose", {
            {"lat_deg", sample.lla.lat_deg},
            {"lon_deg", sample.lla.lon_deg},
            {"alt_ellipsoidal_m", sample.lla.alt_m},
            {"vx_east_mps", sample.vel_enu.x()},
            {"vy_north_mps", sample.vel_enu.y()},
            {"vz_up_mps", sample.vel_enu.z()},
            {"quat_w", sample.orientation.w()},
            {"quat_x", sample.orientation.x()},
            {"quat_y", sample.orientation.y()},
            {"quat_z", sample.orientation.z()}
        }},
        {"damage_level", static_cast<int>(sample.damage_level)},
        {"state_tag", sample.state_tag}
    };
}

nlohmann::json BridgeJsonCodec::encode_track_report(const sim_core::TrackState& track,
                                                    const sim_core::ISpatialWorld& world,
                                                    const std::string& epoch_utc,
                                                    sim_core::SimTimeUs sim_time_us) {
    const sim_core::LlaCoord lla = world.coord_frame().enu_to_lla(track.pos_enu);
    return {
        {"timestamp", encode_timestamp(epoch_utc, sim_time_us)},
        {"sensor_entity_id", track.sensor_entity_id},
        {"track_id", track.track_id},
        {"sensor_type", track.sensor_type},
        {"estimated_pose", {
            {"lat_deg", lla.lat_deg},
            {"lon_deg", lla.lon_deg},
            {"alt_ellipsoidal_m", lla.alt_m},
            {"vx_east_mps", track.vel_enu.x()},
            {"vy_north_mps", track.vel_enu.y()},
            {"vz_up_mps", track.vel_enu.z()},
            {"quat_w", 1.0},
            {"quat_x", 0.0},
            {"quat_y", 0.0},
            {"quat_z", 0.0}
        }},
        {"pos_std_m", track.pos_std_m},
        {"ang_jitter_rad", track.ang_jitter_rad},
        {"snr_db", track.snr_db},
        {"identification_prob", track.identification_prob},
        {"background_medium", sim_core::to_string(track.background_medium)},
        {"observed_bda", static_cast<int>(track.observed_bda)}
    };
}

nlohmann::json BridgeJsonCodec::encode_damage_event(const sim_core::SimEvent& ev,
                                                    const std::string& epoch_utc) {
    const auto& d = ev.data;
    const int new_dmg = d.contains("new_damage_level")
                            ? parse_damage_level_enum(d["new_damage_level"])
                            : (d.contains("damage_level") ? parse_damage_level_enum(d["damage_level"]) : 0);
    return {
        {"timestamp", encode_timestamp(epoch_utc, ev.timestamp_us)},
        {"effector_entity_id", ev.actor_id},
        {"target_entity_id", ev.target_id},
        {"effect_type", d.value("effect_type", d.value("kind", ev.category))},
        {"component_id", d.value("component", d.value("component_id", std::string()))},
        {"miss_distance_m", d.value("miss_m", d.value("miss_distance_m", -1.0))},
        {"hit_prob", d.value("p_hit", d.value("hit_prob", 0.0))},
        {"new_damage_level", new_dmg},
        {"detail_json", d.dump()}
    };
}

nlohmann::json BridgeJsonCodec::encode_command_inject(const BridgeCommandInject& cmd) {
    return {
        {"timestamp", {
            {"scenario_epoch_utc_ms", cmd.scenario_epoch_utc_ms},
            {"sim_time_us", cmd.sim_time_us}
        }},
        {"command_type", cmd.command_type},
        {"defender_entity_id", cmd.defender_entity_id},
        {"effector_id", cmd.effector_id},
        {"target_track_id", cmd.target_track_id},
        {"payload_json", cmd.payload.dump()}
    };
}

bool BridgeJsonCodec::decode_command_inject(const nlohmann::json& j, BridgeCommandInject& out) {
    if (!j.is_object() || !j.contains("command_type") || !j["command_type"].is_string()) return false;
    out = BridgeCommandInject{};
    if (j.contains("timestamp") && j["timestamp"].is_object()) {
        out.scenario_epoch_utc_ms = j["timestamp"].value("scenario_epoch_utc_ms", int64_t{0});
        out.sim_time_us = j["timestamp"].value("sim_time_us", sim_core::SimTimeUs{0});
    }
    out.command_type = j["command_type"].get<std::string>();
    out.defender_entity_id = j.value("defender_entity_id", sim_core::EntityId{0});
    out.effector_id = j.value("effector_id", std::string());
    out.target_track_id = j.value("target_track_id", sim_core::TrackId{0});
    const std::string pstr = j.value("payload_json", std::string("{}"));
    try {
        out.payload = pstr.empty() ? nlohmann::json::object() : nlohmann::json::parse(pstr);
    } catch (...) {
        return false;
    }
    return true;
}

nlohmann::json BridgeJsonCodec::encode_decision_request(const sim_core::DecisionContext& ctx,
                                                        const sim_core::ISpatialWorld& world,
                                                        const std::string& epoch_utc) {
    nlohmann::json tracks_arr = nlohmann::json::array();
    for (const auto& tr : ctx.perceived_tracks) {
        tracks_arr.push_back(encode_track_report(tr, world, epoch_utc, ctx.sim_time_us));
    }
    nlohmann::json eff_arr = nlohmann::json::array();
    for (const auto& e : ctx.effectors) {
        eff_arr.push_back({
            {"effector_id", e.effector_id},
            {"effector_type", e.effector_type},
            {"priority", e.priority},
            {"min_range_m", e.min_range_m},
            {"max_range_m", e.max_range_m},
            {"ammo_remaining", e.ammo_remaining},
            {"active_engagements", e.active_engagements},
            {"max_channels", e.max_channels},
            {"ready", e.ready},
            {"cooldown_remaining_s", e.cooldown_remaining_s},
            {"assigned_tracks", e.assigned_tracks}
        });
    }
    nlohmann::json roe_j = {
        {"weapon_priority", ctx.roe.weapon_priority},
        {"use_observed_bda", ctx.roe.use_observed_bda},
        {"max_salvo_per_target", ctx.roe.max_salvo_per_target},
        {"reengage_cooldown_s", ctx.roe.reengage_cooldown_s},
        {"bda_loss_confirm_s", ctx.roe.bda_loss_confirm_s},
        {"hold_fire", ctx.roe.hold_fire},
        {"protected_radius_m", ctx.roe.protected_radius_m},
        {"enabled_effectors", ctx.roe.enabled_effectors}
    };
    return {
        {"timestamp", encode_timestamp(epoch_utc, ctx.sim_time_us)},
        {"defender_entity_id", ctx.defender_id},
        {"perceived_tracks", std::move(tracks_arr)},
        {"effectors_status_json", eff_arr.dump()},
        {"roe_policy_json", roe_j.dump()}
    };
}

std::vector<sim_core::EngagementOrder> BridgeJsonCodec::decode_decision_response(const nlohmann::json& j) {
    std::vector<sim_core::EngagementOrder> out;
    if (!j.is_object() || !j.contains("orders") || !j["orders"].is_array()) return out;
    for (const auto& item : j["orders"]) {
        if (!item.is_object()) continue;
        sim_core::EngagementOrder ord;
        ord.effector_id = item.value("effector_id", std::string());
        ord.target_track_id = item.value("target_track_id", sim_core::TrackId{0});
        ord.action = parse_order_action(item.value("action", std::string("HOLD_FIRE")));
        if (!ord.effector_id.empty()) out.push_back(std::move(ord));
    }
    return out;
}

}  // namespace sim_integration
