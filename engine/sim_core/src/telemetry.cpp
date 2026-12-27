#include "sim_core/telemetry.hpp"

#include <cstdio>
#include <ctime>
#include <iomanip>
#include <map>
#include <sstream>

namespace sim_core {

namespace {

int64_t parse_iso_utc_to_unix_sec(const std::string& iso) {
    // Parse YYYY-MM-DDTHH:MM:SSZ portably without POSIX timegm
    int y = 2026, mo = 1, d = 1, hh = 0, mm = 0, ss = 0;
    if (std::sscanf(iso.c_str(), "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &hh, &mm, &ss) < 6) {
        return 1767225600LL;  // 2026-01-01T00:00:00Z
    }
    // Howard Hinnant civil-from-days inverse (days since 1970-01-01)
    y -= mo <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const uint64_t yoe = static_cast<uint64_t>(y - era * 400);
    const uint64_t doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const uint64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const int64_t days = era * 146097 + static_cast<int64_t>(doe) - 719468;
    return days * 86400LL + hh * 3600LL + mm * 60LL + ss;
}

std::string unix_us_to_iso(int64_t total_us) {
    const int64_t total_sec = (total_us >= 0) ? (total_us / 1'000'000) : ((total_us - 999'999) / 1'000'000);
    const int64_t frac_us = total_us - total_sec * 1'000'000;
    const int64_t days = (total_sec >= 0) ? (total_sec / 86400LL) : ((total_sec - 86399LL) / 86400LL);
    const int64_t sod = total_sec - days * 86400LL;

    // Howard Hinnant civil_from_days
    const int64_t z = days + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const uint64_t doe = static_cast<uint64_t>(z - era * 146097);
    const uint64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int64_t y = static_cast<int64_t>(yoe) + era * 400;
    const uint64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint64_t mp = (5 * doy + 2) / 153;
    const uint64_t d = doy - (153 * mp + 2) / 5 + 1;
    const uint64_t m = mp + (mp < 10 ? 3 : -9);
    y += (m <= 2);

    const int64_t hh = sod / 3600;
    const int64_t mm = (sod % 3600) / 60;
    const int64_t ss = sod % 60;
    const int64_t ms = frac_us / 1000;

    char buf[64];
    std::snprintf(buf, sizeof(buf), "%04lld-%02llu-%02lluT%02lld:%02lld:%02lld.%03lldZ",
                  static_cast<long long>(y),
                  static_cast<unsigned long long>(m),
                  static_cast<unsigned long long>(d),
                  static_cast<long long>(hh),
                  static_cast<long long>(mm),
                  static_cast<long long>(ss),
                  static_cast<long long>(ms));
    return std::string(buf);
}

nlohmann::json hex_to_rgba(const std::string& hex, int alpha = 255) {
    unsigned int r = 0, g = 229, b = 255;
    if (hex.size() == 7 && hex[0] == '#') {
        std::sscanf(hex.c_str() + 1, "%02x%02x%02x", &r, &g, &b);
    }
    return nlohmann::json::array({static_cast<int>(r), static_cast<int>(g), static_cast<int>(b), alpha});
}

}  // namespace

nlohmann::json TelemetryFrame::to_json() const {
    nlohmann::json j;
    j["scenario_epoch_utc"] = scenario_epoch_utc;
    j["timestamp_utc"] = CzmlExporter::format_utc_offset(scenario_epoch_utc, sim_time_us);
    j["sim_time_us"] = sim_time_us;
    j["sim_time_s"] = us_to_sec(sim_time_us);
    j["time_scale"] = time_scale;
    j["detail_level"] = to_string(detail_level);
    j["finished"] = finished;
    j["finish_reason"] = finish_reason;

    nlohmann::json ents = nlohmann::json::array();
    for (const auto& e : entities) {
        nlohmann::json ej;
        ej["id"] = e.id;
        ej["name"] = e.name;
        ej["role"] = e.role;
        ej["faction"] = e.faction;
        ej["model_id"] = e.model_id;
        ej["lat_deg"] = e.lla.lat_deg;
        ej["lon_deg"] = e.lla.lon_deg;
        ej["alt_m"] = e.lla.alt_m;
        ej["enu"] = {e.enu_pos.x(), e.enu_pos.y(), e.enu_pos.z()};
        ej["vel_mps"] = {e.vel_enu.x(), e.vel_enu.y(), e.vel_enu.z()};
        ej["speed_mps"] = e.vel_enu.norm();
        ej["heading_deg"] = e.hpr_deg.heading_deg;
        ej["pitch_deg"] = e.hpr_deg.pitch_deg;
        ej["roll_deg"] = e.hpr_deg.roll_deg;
        ej["damage_level"] = to_string(e.damage_level);
        ej["state_tag"] = e.state_tag;
        ej["alive"] = e.alive;
        if (detail_level == DetailLevel::FULL) {
            ej["glb_asset"] = e.glb_asset;
            ej["mesh_axis_fix"] = {
                {"heading_offset_deg", e.mesh_axis_fix.heading_offset_deg},
                {"pitch_offset_deg", e.mesh_axis_fix.pitch_offset_deg},
                {"roll_offset_deg", e.mesh_axis_fix.roll_offset_deg},
                {"scale", e.mesh_axis_fix.scale},
                {"min_pixel_size", e.mesh_axis_fix.min_pixel_size}
            };
            ej["components_health"] = e.components_health;
        }
        ents.push_back(std::move(ej));
    }
    j["entities"] = std::move(ents);

    if (detail_level == DetailLevel::FULL) {
        nlohmann::json vis = nlohmann::json::array();
        for (const auto& v : visuals) {
            vis.push_back({
                {"kind", v.kind},
                {"source_id", v.source_id},
                {"target_id", v.target_id},
                {"origin_enu", {v.origin_enu.x(), v.origin_enu.y(), v.origin_enu.z()}},
                {"target_enu", {v.target_enu.x(), v.target_enu.y(), v.target_enu.z()}},
                {"radius_m", v.radius_m},
                {"azimuth_deg", v.azimuth_deg},
                {"half_angle_deg", v.half_angle_deg},
                {"color_hex", v.color_hex},
                {"label", v.label}
            });
        }
        j["visuals"] = std::move(vis);
    }

    nlohmann::json evs = nlohmann::json::array();
    for (const auto& ev : events) {
        evs.push_back({
            {"sim_time_us", ev.timestamp_us},
            {"sim_time_s", us_to_sec(ev.timestamp_us)},
            {"category", ev.category},
            {"actor_id", ev.actor_id},
            {"target_id", ev.target_id},
            {"message", ev.message},
            {"data", ev.data}
        });
    }
    j["events"] = std::move(evs);
    j["hud_stats"] = hud_stats;
    return j;
}

std::string CzmlExporter::format_utc_offset(const std::string& epoch_iso, SimTimeUs offset_us) {
    const int64_t base_us = parse_iso_utc_to_unix_sec(epoch_iso) * 1'000'000LL;
    return unix_us_to_iso(base_us + offset_us);
}

nlohmann::json CzmlExporter::build_czml(const std::string& scenario_name,
                                        const std::string& epoch_utc_iso,
                                        SimTimeUs duration_us,
                                        const std::vector<CzmlSampleRecord>& samples,
                                        const nlohmann::json& map_metadata) {
    const std::string start_iso = format_utc_offset(epoch_utc_iso, 0);
    const std::string stop_iso = format_utc_offset(epoch_utc_iso, std::max<SimTimeUs>(duration_us, 1'000'000));

    nlohmann::json czml = nlohmann::json::array();
    czml.push_back({
        {"id", "document"},
        {"name", scenario_name},
        {"version", "1.0"},
        {"clock", {
            {"interval", start_iso + "/" + stop_iso},
            {"currentTime", start_iso},
            {"multiplier", 1.0},
            {"range", "CLAMPED"},
            {"step", "SYSTEM_CLOCK_MULTIPLIER"}
        }}
    });
    (void)map_metadata;

    struct TrackBuf {
        EntityPoseSample meta;
        SimTimeUs first_us{0};
        SimTimeUs last_us{0};
        std::vector<double> carto_samples;
        DamageLevel last_dmg{DamageLevel::L0_NONE};
        bool ended_dead{false};
    };

    std::map<EntityId, TrackBuf> tracks;
    for (const auto& s : samples) {
        const double t_s = us_to_sec(s.sim_time_us);
        for (const auto& e : s.entities) {
            auto it = tracks.find(e.id);
            if (it == tracks.end()) {
                TrackBuf buf;
                buf.meta = e;
                buf.first_us = s.sim_time_us;
                buf.last_us = s.sim_time_us;
                it = tracks.emplace(e.id, std::move(buf)).first;
            }
            if (it->second.ended_dead) continue;
            it->second.last_us = s.sim_time_us;
            it->second.last_dmg = e.damage_level;
            it->second.carto_samples.push_back(t_s);
            it->second.carto_samples.push_back(e.lla.lon_deg);
            it->second.carto_samples.push_back(e.lla.lat_deg);
            it->second.carto_samples.push_back(e.lla.alt_m);
            if (!e.alive && e.role == "missile") {
                it->second.ended_dead = true;
            }
        }
    }

    for (const auto& [id, buf] : tracks) {
        const std::string ent_avail =
            format_utc_offset(epoch_utc_iso, buf.first_us) + "/" +
            format_utc_offset(epoch_utc_iso, std::max(buf.last_us, buf.first_us + 100'000));

        std::string color = "#38bdf8";
        if (buf.meta.faction == "red") color = "#f43f5e";
        else if (buf.meta.role == "missile") color = "#facc15";

        nlohmann::json packet = {
            {"id", "entity_" + std::to_string(id)},
            {"name", buf.meta.name},
            {"availability", ent_avail},
            {"position", {
                {"epoch", start_iso},
                {"interpolationAlgorithm", "LINEAR"},
                {"interpolationDegree", 1},
                {"cartographicDegrees", buf.carto_samples}
            }},
            {"orientation", {
                {"velocityReference", "#position"}
            }},
            {"label", {
                {"text", buf.meta.name + " [" + to_string(buf.last_dmg) + "]"},
                {"font", "12px sans-serif"},
                {"fillColor", {{"rgba", {255, 255, 255, 255}}}},
                {"outlineColor", {{"rgba", {15, 23, 42, 230}}}},
                {"outlineWidth", 3},
                {"style", "FILL_AND_OUTLINE"},
                {"pixelOffset", {{"cartesian2", {0, -28}}}},
                {"showBackground", true},
                {"backgroundColor", {{"rgba", {15, 23, 42, 165}}}}
            }},
            {"path", {
                {"material", {{"solidColor", {{"color", {{"rgba", hex_to_rgba(color, 210)}}}}}}},
                {"width", buf.meta.role == "missile" ? 3.5 : 2.5},
                {"leadTime", 0},
                {"trailTime", 120},
                {"resolution", 0.2}
            }},
            {"point", {
                {"pixelSize", buf.meta.role == "missile" ? 6 : 8},
                {"color", {{"rgba", hex_to_rgba(color, 255)}}}
            }}
        };

        if (!buf.meta.glb_asset.empty()) {
            packet["model"] = {
                {"gltf", "/assets/models/" + buf.meta.glb_asset},
                {"scale", buf.meta.mesh_axis_fix.scale},
                {"minimumPixelSize", buf.meta.mesh_axis_fix.min_pixel_size}
            };
        }
        czml.push_back(std::move(packet));
    }

    // Add detonation / kill milestone markers
    int marker_idx = 0;
    for (const auto& s : samples) {
        for (const auto& ev : s.events) {
            if (ev.category == "DETONATION" || ev.category == "KILL") {
                if (ev.data.contains("lon_deg") && ev.data.contains("lat_deg") && ev.data.contains("alt_m")) {
                    const std::string t0 = format_utc_offset(epoch_utc_iso, ev.timestamp_us);
                    const std::string t1 = format_utc_offset(epoch_utc_iso, std::max(duration_us, ev.timestamp_us + 2'000'000));
                    czml.push_back({
                        {"id", "event_" + std::to_string(++marker_idx)},
                        {"name", ev.category},
                        {"availability", t0 + "/" + t1},
                        {"position", {
                            {"cartographicDegrees", {
                                ev.data["lon_deg"].get<double>(),
                                ev.data["lat_deg"].get<double>(),
                                ev.data["alt_m"].get<double>()
                            }}
                        }},
                        {"point", {
                            {"pixelSize", ev.category == "DETONATION" ? 16 : 12},
                            {"color", {{"rgba", ev.category == "DETONATION" ? nlohmann::json::array({251, 146, 60, 240}) : nlohmann::json::array({239, 68, 68, 240})}}},
                            {"outlineColor", {{"rgba", {255, 255, 255, 255}}}},
                            {"outlineWidth", 2}
                        }},
                        {"label", {
                            {"text", ev.message},
                            {"font", "12px sans-serif"},
                            {"pixelOffset", {{"cartesian2", {0, -22}}}},
                            {"fillColor", {{"rgba", {254, 240, 138, 255}}}},
                            {"showBackground", true},
                            {"backgroundColor", {{"rgba", {15, 23, 42, 185}}}}
                        }}
                    });
                }
            }
        }
    }

    return czml;
}

}  // namespace sim_core
