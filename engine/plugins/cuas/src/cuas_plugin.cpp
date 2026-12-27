#include "cuas/cuas_plugin.hpp"

#include "sim_core/coordinates.hpp"
#include <algorithm>
#include <cmath>

namespace cuas {

using namespace sim_core;

// Defined in sibling translation units inside cuas_plugin
void register_platform_movers(PluginRegistry& registry);
void register_uav_movers(PluginRegistry& registry);
void register_missile_movers(PluginRegistry& registry);
void register_radar_sensors(PluginRegistry& registry);
void register_eoir_sensors(PluginRegistry& registry);
void register_decision_makers(PluginRegistry& registry);
void register_effectors(PluginRegistry& registry);
void register_damage_models(PluginRegistry& registry);

void register_cuas_plugin(PluginRegistry& registry) {
    register_platform_movers(registry);
    register_uav_movers(registry);
    register_missile_movers(registry);
    register_radar_sensors(registry);
    register_eoir_sensors(registry);
    register_decision_makers(registry);
    register_effectors(registry);
    register_damage_models(registry);
}

namespace {

nlohmann::json merge_params(const nlohmann::json& base, const nlohmann::json& overrides) {
    nlohmann::json out = base.is_object() ? base : nlohmann::json::object();
    if (!overrides.is_object()) return out;
    for (auto it = overrides.begin(); it != overrides.end(); ++it) {
        out[it.key()] = it.value();
    }
    return out;
}

MeshAxisFix parse_axis_fix(const nlohmann::json& item) {
    MeshAxisFix fix;
    if (item.contains("mesh_axis_fix") && item["mesh_axis_fix"].is_object()) {
        const auto& m = item["mesh_axis_fix"];
        fix.heading_offset_deg = m.value("heading_offset_deg", 0.0);
        fix.pitch_offset_deg = m.value("pitch_offset_deg", 0.0);
        fix.roll_offset_deg = m.value("roll_offset_deg", 0.0);
        fix.scale = m.value("scale", 1.0);
        fix.min_pixel_size = m.value("min_pixel_size", 48.0);
    }
    return fix;
}

std::map<std::string, Aabb> default_uav_component_boxes() {
    return {
        {"battery", Aabb{Vec3(-0.08, -0.06, -0.05), Vec3(0.08, 0.06, 0.04)}},
        {"flight_controller", Aabb{Vec3(-0.04, -0.04, 0.02), Vec3(0.04, 0.04, 0.07)}},
        {"propulsion", Aabb{Vec3(-0.32, -0.32, 0.02), Vec3(0.32, 0.32, 0.10)}},
        {"rf_gnss", Aabb{Vec3(-0.06, -0.05, 0.06), Vec3(0.06, 0.05, 0.12)}},
        {"payload_airframe", Aabb{Vec3(0.06, -0.06, -0.08), Vec3(0.18, 0.06, 0.02)}}
    };
}

}  // namespace

void assemble_cuas_scenario(
    const nlohmann::json& scenario_config,
    const nlohmann::json& catalog_map,
    const PluginRegistry& registry,
    const ISpatialWorld& world,
    EnvironmentState& env,
    EntityManager& entities,
    Vec3& protected_center_enu,
    double& max_duration_s,
    std::string& epoch_utc) {
    epoch_utc = scenario_config.value("epoch_utc", std::string("2026-01-01T08:00:00Z"));
    max_duration_s = scenario_config.value("max_duration_s", 45.0);

    // Environment
    if (scenario_config.contains("environment")) {
        const auto& ej = scenario_config["environment"];
        if (ej.contains("wind_enu_mps") && ej["wind_enu_mps"].is_array() && ej["wind_enu_mps"].size() >= 3) {
            env.wind_enu_mps = Vec3(ej["wind_enu_mps"][0].get<double>(),
                                    ej["wind_enu_mps"][1].get<double>(),
                                    ej["wind_enu_mps"][2].get<double>());
        }
        env.visibility_km = ej.value("visibility_km", 12.0);
        env.ambient_temp_c = ej.value("ambient_temp_c", 20.0);
        env.is_daytime = ej.value("is_daytime", true);
        env.clutter_scale = ej.value("clutter_scale", 1.0);
    }

    if (scenario_config.contains("protected_center_enu") &&
        scenario_config["protected_center_enu"].is_array() &&
        scenario_config["protected_center_enu"].size() >= 2) {
        const double px = scenario_config["protected_center_enu"][0].get<double>();
        const double py = scenario_config["protected_center_enu"][1].get<double>();
        const double pz = scenario_config["protected_center_enu"].size() >= 3
                              ? scenario_config["protected_center_enu"][2].get<double>()
                              : world.height_at(px, py);
        protected_center_enu = Vec3(px, py, pz);
    }

    auto lookup_catalog = [&catalog_map](const std::string& id) -> nlohmann::json {
        if (catalog_map.is_object() && catalog_map.contains(id)) return catalog_map[id];
        return nlohmann::json::object();
    };

    // Assemble defenders
    if (scenario_config.contains("defenders") && scenario_config["defenders"].is_array()) {
        for (const auto& dj : scenario_config["defenders"]) {
            const std::string plat_id = dj.value("platform_model_id", "");
            const nlohmann::json plat_cat = lookup_catalog(plat_id);
            Entity& ent = entities.create_entity(dj.value("name", "防御节点"), "platform", "blue");
            ent.model_id = plat_id;
            ent.glb_asset = dj.value("glb_asset", plat_cat.value("glb_asset", std::string("defense_station.glb")));
            ent.mesh_axis_fix = parse_axis_fix(plat_cat);
            if (dj.contains("mesh_axis_fix")) ent.mesh_axis_fix = parse_axis_fix(dj);

            const std::string mover_type = dj.value("mover_type", plat_cat.value("model_type", std::string("static_platform")));
            nlohmann::json mover_params = merge_params(plat_cat.value("params", nlohmann::json::object()),
                                                       dj.value("mover_params", nlohmann::json::object()));
            if (dj.contains("pos_enu")) mover_params["pos_enu"] = dj["pos_enu"];
            if (dj.contains("waypoints_enu")) mover_params["waypoints_enu"] = dj["waypoints_enu"];
            if (dj.contains("speed_mps")) mover_params["speed_mps"] = dj["speed_mps"];
            ent.mover = registry.create_mover(mover_type, mover_params);

            // Place initial position on terrain
            if (mover_params.contains("pos_enu") && mover_params["pos_enu"].is_array() &&
                mover_params["pos_enu"].size() >= 2) {
                const double x = mover_params["pos_enu"][0].get<double>();
                const double y = mover_params["pos_enu"][1].get<double>();
                ent.transform.pos = Vec3(x, y, world.height_at(x, y) + mover_params.value("mount_height_m", 2.5));
            } else if (mover_params.contains("waypoints_enu") && mover_params["waypoints_enu"].is_array() &&
                       !mover_params["waypoints_enu"].empty()) {
                const auto& w0 = mover_params["waypoints_enu"][0];
                const double x = w0[0].get<double>();
                const double y = w0[1].get<double>();
                ent.transform.pos = Vec3(x, y, world.height_at(x, y) + mover_params.value("mount_height_m", 2.8));
            }
            ent.prev_transform = ent.transform;

            // Attach sensors
            if (dj.contains("sensors") && dj["sensors"].is_array()) {
                for (const auto& sj : dj["sensors"]) {
                    const std::string sid = sj.is_string() ? sj.get<std::string>() : sj.value("model_id", "");
                    const nlohmann::json scat = lookup_catalog(sid);
                    const std::string stype = (sj.is_object() && sj.contains("model_type"))
                                                  ? sj["model_type"].get<std::string>()
                                                  : scat.value("model_type", std::string("radar_eq"));
                    const nlohmann::json sparams = merge_params(
                        scat.value("params", nlohmann::json::object()),
                        sj.is_object() ? sj.value("overrides", nlohmann::json::object()) : nlohmann::json::object());
                    if (auto s = registry.create_sensor(stype, sparams)) {
                        ent.sensors.push_back(std::move(s));
                    }
                }
            }

            // Attach weapons/effectors
            if (dj.contains("weapons") && dj["weapons"].is_array()) {
                int widx = 0;
                for (const auto& wj : dj["weapons"]) {
                    widx++;
                    const std::string wid = wj.is_string() ? wj.get<std::string>() : wj.value("model_id", "");
                    const nlohmann::json wcat = lookup_catalog(wid);
                    const std::string wtype = (wj.is_object() && wj.contains("model_type"))
                                                  ? wj["model_type"].get<std::string>()
                                                  : wcat.value("model_type", std::string("micro_missile"));
                    nlohmann::json wparams = merge_params(
                        wcat.value("params", nlohmann::json::object()),
                        wj.is_object() ? wj.value("overrides", nlohmann::json::object()) : nlohmann::json::object());
                    if (!wparams.contains("name") && wcat.contains("name")) wparams["name"] = wcat["name"];
                    if (!wparams.contains("glb_asset") && wcat.contains("glb_asset")) wparams["glb_asset"] = wcat["glb_asset"];
                    wparams["model_id"] = wid;
                    const std::string eid = (wj.is_object() && wj.contains("effector_id"))
                                                ? wj["effector_id"].get<std::string>()
                                                : (wid.empty() ? ("weapon_" + std::to_string(widx)) : wid);
                    if (auto eff = registry.create_effector(wtype, eid, wparams)) {
                        ent.effectors.push_back(std::move(eff));
                    }
                }
            }

            // Attach pluggable decision maker (default: rule_based_roe)
            const std::string dm_type = dj.value("decision_maker", std::string("rule_based_roe"));
            ent.decision_maker = registry.create_decision_maker(dm_type, dj.value("decision_params", nlohmann::json::object()));
            if (dj.contains("roe")) {
                ent.properties["roe"] = dj["roe"];
            }
        }
    }

    // Assemble hostile targets
    if (scenario_config.contains("targets") && scenario_config["targets"].is_array()) {
        for (const auto& tj : scenario_config["targets"]) {
            const std::string tid = tj.value("model_id", "uav_quad_small");
            const nlohmann::json tcat = lookup_catalog(tid);
            Entity& ent = entities.create_entity(tj.value("name", "来袭无人机"), "uav", "red");
            ent.model_id = tid;
            ent.glb_asset = tj.value("glb_asset", tcat.value("glb_asset", std::string("uav_quadrotor.glb")));
            ent.mesh_axis_fix = parse_axis_fix(tcat);
            if (tj.contains("mesh_axis_fix")) ent.mesh_axis_fix = parse_axis_fix(tj);

            nlohmann::json params = merge_params(tcat.value("params", nlohmann::json::object()),
                                                 tj.value("overrides", nlohmann::json::object()));
            if (tj.contains("waypoints_enu")) params["waypoints_enu"] = tj["waypoints_enu"];
            if (tj.contains("waypoints_agl")) params["waypoints_agl"] = tj["waypoints_agl"];
            if (tj.contains("speed_mps")) params["speed_mps"] = tj["speed_mps"];

            ent.rcs_m2 = params.value("rcs_m2", 0.025);
            ent.visual_size_m = params.value("visual_size_m", 0.55);
            ent.thermal_contrast_k = params.value("thermal_contrast_k", 12.0);
            ent.component_boxes_body = default_uav_component_boxes();

            const std::string mover_type = tj.value("mover_type", tcat.value("model_type", std::string("uav_multirotor")));
            ent.mover = registry.create_mover(mover_type, params);
            ent.damage_model = registry.create_damage_model("uav_component_tree", params);

            if (params.contains("waypoints_enu") && params["waypoints_enu"].is_array() &&
                !params["waypoints_enu"].empty()) {
                const auto& w0 = params["waypoints_enu"][0];
                const double x = w0[0].get<double>();
                const double y = w0[1].get<double>();
                const double z = w0[2].get<double>();
                const bool agl = params.value("waypoints_agl", true);
                ent.transform.pos = Vec3(x, y, agl ? (world.height_at(x, y) + z) : z);
            }
            ent.prev_transform = ent.transform;
        }
    }
}

}  // namespace cuas
