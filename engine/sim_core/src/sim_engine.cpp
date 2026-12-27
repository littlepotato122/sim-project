#include "sim_core/sim_engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <thread>

namespace sim_core {

namespace {

bool any_hostile_within_substep_range(const EntityManager& em, double threshold_m) {
    const auto& snaps = em.snapshots();
    const double th_sq = threshold_m * threshold_m;
    for (const auto& actor : snaps) {
        if (!actor.alive) continue;
        const Entity* e = em.find(actor.id);
        if (!e || !e->mover || !e->mover->requires_substep()) continue;
        for (const auto& tgt : snaps) {
            if (!tgt.alive || tgt.id == actor.id || tgt.faction == actor.faction) continue;
            if ((tgt.transform.pos - actor.transform.pos).squaredNorm() <= th_sq) {
                return true;
            }
        }
    }
    return false;
}

}  // namespace

nlohmann::json apply_scenario_perturbations(const nlohmann::json& base_cfg,
                                            const nlohmann::json& catalog_map,
                                            const PerturbationConfig& pert,
                                            DeterministicRng& prng,
                                            double& out_az_deg,
                                            double& out_alt_agl,
                                            double& out_wind) {
    nlohmann::json cfg = base_cfg;
    const double az_delta = pert.azimuth_spread_deg > 0.0
                                ? prng.uniform(-pert.azimuth_spread_deg, pert.azimuth_spread_deg)
                                : 0.0;
    const double alt_delta = pert.altitude_spread_m > 0.0
                                 ? prng.uniform(-pert.altitude_spread_m, pert.altitude_spread_m)
                                 : 0.0;
    const double spd_delta = pert.speed_spread_mps > 0.0
                                 ? prng.uniform(-pert.speed_spread_mps, pert.speed_spread_mps)
                                 : 0.0;

    // Wind perturbation
    if (pert.wind_speed_max_mps > 0.0) {
        const double w_spd = prng.uniform(0.0, pert.wind_speed_max_mps);
        const double w_ang = prng.uniform(0.0, 2.0 * kPi);
        cfg["environment"]["wind_enu_mps"] = {w_spd * std::cos(w_ang), w_spd * std::sin(w_ang), 0.0};
        out_wind = w_spd;
    } else if (cfg.contains("environment") && cfg["environment"].contains("wind_enu_mps")) {
        const auto& w = cfg["environment"]["wind_enu_mps"];
        if (w.is_array() && w.size() >= 2) {
            out_wind = std::hypot(w[0].get<double>(), w[1].get<double>());
        }
    }

    if (pert.visibility_min_km > 0.0 && cfg.contains("environment")) {
        const double vmax = cfg["environment"].value("visibility_km", 12.0);
        const double vmin = std::min(pert.visibility_min_km, vmax);
        cfg["environment"]["visibility_km"] = prng.uniform(vmin, vmax);
    }

    // Rotate target waypoints around defended center by az_delta
    Vec3 center = Vec3::Zero();
    if (cfg.contains("protected_center_enu") && cfg["protected_center_enu"].is_array() &&
        cfg["protected_center_enu"].size() >= 2) {
        center.x() = cfg["protected_center_enu"][0].get<double>();
        center.y() = cfg["protected_center_enu"][1].get<double>();
    }

    const double ca = std::cos(deg_to_rad(az_delta));
    const double sa = std::sin(deg_to_rad(az_delta));

    if (cfg.contains("targets") && cfg["targets"].is_array() && !cfg["targets"].empty()) {
        for (auto& tgt : cfg["targets"]) {
            if (tgt.contains("waypoints_enu") && tgt["waypoints_enu"].is_array() &&
                !tgt["waypoints_enu"].empty()) {
                for (auto& wp : tgt["waypoints_enu"]) {
                    if (wp.is_array() && wp.size() >= 3) {
                        const double dx = wp[0].get<double>() - center.x();
                        const double dy = wp[1].get<double>() - center.y();
                        wp[0] = center.x() + dx * ca - dy * sa;
                        wp[1] = center.y() + dx * sa + dy * ca;
                        wp[2] = std::max(10.0, wp[2].get<double>() + alt_delta);
                    }
                }
                const auto& w0 = tgt["waypoints_enu"][0];
                const double rx = w0[0].get<double>() - center.x();
                const double ry = w0[1].get<double>() - center.y();
                double az = rad_to_deg(std::atan2(rx, ry));
                if (az < 0.0) az += 360.0;
                out_az_deg = az;
                out_alt_agl = w0[2].get<double>();
            }
            if (spd_delta != 0.0) {
                double base_spd = 16.0;
                if (tgt.contains("speed_mps")) {
                    base_spd = tgt["speed_mps"].get<double>();
                } else if (catalog_map.is_object() && tgt.contains("model_id")) {
                    const std::string mid = tgt["model_id"].get<std::string>();
                    if (catalog_map.contains(mid) && catalog_map[mid].contains("params")) {
                        base_spd = catalog_map[mid]["params"].value("speed_mps", 16.0);
                    }
                }
                tgt["speed_mps"] = std::max(4.0, base_spd + spd_delta);
            }
        }
    }
    return cfg;
}

nlohmann::json TrialMetrics::to_json() const {
    return {
        {"trial_index", trial_index},
        {"trial_seed", trial_seed},
        {"attack_azimuth_deg", attack_azimuth_deg},
        {"uav_start_alt_agl_m", uav_start_alt_agl_m},
        {"wind_speed_mps", wind_speed_mps},
        {"detected", detected},
        {"tracked", tracked},
        {"engaged", engaged},
        {"detect_time_s", detect_time_s},
        {"detect_range_m", detect_range_m},
        {"track_lock_time_s", track_lock_time_s},
        {"first_engage_time_s", first_engage_time_s},
        {"kill_time_s", kill_time_s},
        {"sim_duration_s", sim_duration_s},
        {"miss_distance_m", miss_distance_m},
        {"closest_approach_m", closest_approach_m},
        {"min_dist_to_asset_m", min_dist_to_asset_m},
        {"missiles_fired", missiles_fired},
        {"bda_ceasefire_count", bda_ceasefire_count},
        {"eo_mountain_bg_samples", eo_mountain_bg_samples},
        {"eo_sky_bg_samples", eo_sky_bg_samples},
        {"eo_track_breaks", eo_track_breaks},
        {"damage_level", to_string(max_damage_level)},
        {"killed_component", killed_component},
        {"primary_effector", primary_effector},
        {"finish_reason", finish_reason},
        {"extra", extra}
    };
}

nlohmann::json MonteCarloSummary::to_json(bool include_trials) const {
    nlohmann::json j = {
        {"total_trials", total_trials},
        {"master_seed", master_seed},
        {"elapsed_ms", elapsed_ms},
        {"pd", pd},
        {"p_track", p_track},
        {"p_engage", p_engage},
        {"pk_mission", pk_mission},
        {"pk_hard", pk_hard},
        {"mean_detect_range_m", mean_detect_range_m},
        {"mean_detect_time_s", mean_detect_time_s},
        {"mean_engage_time_s", mean_engage_time_s},
        {"mean_kill_time_s", mean_kill_time_s},
        {"mean_miss_distance_m", mean_miss_distance_m},
        {"mean_missiles_fired", mean_missiles_fired},
        {"component_kills", component_kills},
        {"damage_distribution", damage_distribution},
        {"azimuth_bins", azimuth_bins}
    };
    if (include_trials) {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& t : trials) arr.push_back(t.to_json());
        j["trials"] = std::move(arr);
    }
    return j;
}

SimEngine::SimEngine(const PluginRegistry& registry, std::shared_ptr<const ISpatialWorld> world)
    : registry_(registry), world_(std::move(world)) {}

void SimEngine::load_scenario(const nlohmann::json& scenario_config,
                              const nlohmann::json& catalog_map,
                              uint64_t seed) {
    entities_.clear();
    event_bus_.clear();
    interaction_bus_.clear();
    track_pool_.clear();
    czml_samples_.clear();

    seed_ = seed;
    rng_.reseed(seed);
    sim_time_us_ = 0;
    tick_count_ = 0;
    finished_ = false;
    finish_reason_.clear();

    detected_ = false;
    tracked_ = false;
    engaged_ = false;
    detect_time_s_ = -1.0;
    detect_range_m_ = -1.0;
    track_lock_time_s_ = -1.0;
    first_engage_time_s_ = -1.0;
    kill_time_s_ = -1.0;
    best_miss_m_ = -1.0;
    closest_approach_m_ = 1e9;
    min_dist_to_asset_m_ = 1e9;
    missiles_fired_ = 0;
    bda_ceasefire_count_ = 0;
    eo_mountain_bg_samples_ = 0;
    eo_sky_bg_samples_ = 0;
    eo_track_breaks_ = 0;
    primary_effector_.clear();
    attack_azimuth_deg_ = 0.0;
    uav_start_alt_agl_m_ = 0.0;
    wind_speed_mps_ = 0.0;

    scenario_name_ = scenario_config.value("name", "Unnamed Scenario");
    double max_duration_s = scenario_config.value("max_duration_s", 45.0);

    if (assembler_) {
        assembler_(scenario_config, catalog_map, registry_, *world_, env_,
                   entities_, protected_center_enu_, max_duration_s, epoch_utc_);
    }
    max_duration_us_ = sec_to_us(std::max(1.0, max_duration_s));
    wind_speed_mps_ = std::hypot(env_.wind_enu_mps.x(), env_.wind_enu_mps.y());

    // Capture initial geometry KPIs
    for (const auto* e : entities_.all_sorted()) {
        if (e->role == "uav" && e->faction == "red") {
            const double dx = e->transform.pos.x() - protected_center_enu_.x();
            const double dy = e->transform.pos.y() - protected_center_enu_.y();
            double az = rad_to_deg(std::atan2(dx, dy));
            if (az < 0.0) az += 360.0;
            attack_azimuth_deg_ = az;
            uav_start_alt_agl_m_ = e->transform.pos.z() - world_->height_at(e->transform.pos.x(), e->transform.pos.y());
            break;
        }
    }

    entities_.flush_pending_spawns();
    entities_.capture_snapshots();

    if (record_czml_) {
        TelemetryFrame init = build_telemetry_frame({}, {});
        czml_samples_.push_back(CzmlSampleRecord{0, init.entities, {}, {}});
    }
}

TelemetryFrame SimEngine::step_once() {
    if (finished_) {
        return build_telemetry_frame({}, {});
    }

    std::vector<VisualPrimitive> visuals;
    // ------------------------------------------------------------------
    // PHASE 1: Environment & External Adapter Inputs
    // ------------------------------------------------------------------
    if (adapter_) {
        adapter_->poll_inputs(sim_time_us_, entities_, event_bus_);
    }
    entities_.flush_pending_spawns();
    entities_.capture_snapshots();

    // ------------------------------------------------------------------
    // PHASE 2: Kinematics Advancement (with automatic 1 ms RK4 sub-stepping)
    // ------------------------------------------------------------------
    auto sorted_entities = entities_.all_sorted();
    const bool use_substep = any_hostile_within_substep_range(entities_, 150.0);

    if (!use_substep) {
        for (Entity* e : sorted_entities) {
            e->prev_transform = e->transform;
            if (e->alive && e->mover) {
                e->mover->step(*e, sim_time_us_, kBaseStepUs, *world_, env_, entities_,
                               rng_, event_bus_, interaction_bus_);
                e->state_tag = e->mover->state_tag();
            }
        }
    } else {
        // Save pre-step state and run 10 deterministic 1 ms sub-steps across all active movers
        for (Entity* e : sorted_entities) e->prev_transform = e->transform;
        for (int s = 0; s < kSubStepsPerBase; ++s) {
            const SimTimeUs sub_t = sim_time_us_ + static_cast<SimTimeUs>(s) * kSubStepUs;
            entities_.capture_snapshots();
            for (Entity* e : sorted_entities) {
                if (e->alive && e->mover) {
                    e->mover->step(*e, sub_t, kSubStepUs, *world_, env_, entities_,
                                   rng_, event_bus_, interaction_bus_);
                    e->state_tag = e->mover->state_tag();
                }
            }
        }
    }

    // Track closest approach and distance to protected asset
    for (const Entity* e : sorted_entities) {
        if (e->role == "uav" && e->faction == "red") {
            const double d_asset = (e->transform.pos - protected_center_enu_).norm();
            if (d_asset < min_dist_to_asset_m_) min_dist_to_asset_m_ = d_asset;
        }
        if (e->role == "missile" && e->mover) {
            const double miss = e->mover->last_miss_distance_m();
            if (miss >= 0.0 && (best_miss_m_ < 0.0 || miss < best_miss_m_)) {
                best_miss_m_ = miss;
            }
            const EntityId tid = e->mover->target_entity_id();
            if (tid != 0) {
                const Entity* tgt = entities_.find(tid);
                if (tgt) {
                    const double d = (e->transform.pos - tgt->transform.pos).norm();
                    if (d < closest_approach_m_) closest_approach_m_ = d;
                }
            }
        }
    }

    // Advance integer microsecond logical clock deterministically
    sim_time_us_ += kBaseStepUs;
    tick_count_++;
    entities_.capture_snapshots();

    // ------------------------------------------------------------------
    // PHASE 3: Multi-Target Sensors, EKF Tracking & Observed BDA
    // ------------------------------------------------------------------
    for (Entity* e : sorted_entities) {
        if (!e->alive || e->sensors.empty()) continue;
        for (auto& sensor : e->sensors) {
            sensor->step(*e, sim_time_us_, kBaseStepUs, *world_, env_, entities_,
                         rng_, track_pool_, event_bus_, visuals);
        }
    }

    // ------------------------------------------------------------------
    // PHASE 4: Pluggable Decision Maker (ROE / AI) & Effector Actions
    // ------------------------------------------------------------------
    for (Entity* e : sorted_entities) {
        if (!e->alive || e->effectors.empty()) continue;
        if (e->decision_maker) {
            DecisionContext ctx;
            ctx.sim_time_us = sim_time_us_;
            ctx.defender_id = e->id;
            ctx.defender_pos_enu = e->transform.pos;
            ctx.perceived_tracks = track_pool_;
            for (const auto& eff : e->effectors) {
                ctx.effectors.push_back(eff->status());
            }
            // Load ROE policy stored in defender properties if present
            if (e->properties.contains("roe")) {
                const auto& rj = e->properties["roe"];
                if (rj.contains("weapon_priority") && rj["weapon_priority"].is_array()) {
                    ctx.roe.weapon_priority = rj["weapon_priority"].get<std::vector<std::string>>();
                }
                if (rj.contains("enabled_effectors") && rj["enabled_effectors"].is_array()) {
                    ctx.roe.enabled_effectors = rj["enabled_effectors"].get<std::vector<std::string>>();
                }
                ctx.roe.use_observed_bda = rj.value("use_observed_bda", true);
                ctx.roe.max_salvo_per_target = rj.value("max_salvo_per_target", 2);
                ctx.roe.reengage_cooldown_s = rj.value("reengage_cooldown_s", 2.0);
                ctx.roe.bda_loss_confirm_s = rj.value("bda_loss_confirm_s", 1.5);
                ctx.roe.hold_fire = rj.value("hold_fire", false);
                ctx.roe.protected_radius_m = rj.value("protected_radius_m", 200.0);
            }
            ctx.roe.protected_center_enu = protected_center_enu_;

            auto orders = e->decision_maker->decide(ctx);
            for (const auto& ord : orders) {
                for (auto& eff : e->effectors) {
                    if (eff->effector_id() == ord.effector_id) {
                        eff->apply_order(ord);
                    }
                }
            }
        }

        for (auto& eff : e->effectors) {
            eff->step(*e, sim_time_us_, kBaseStepUs, *world_, env_, entities_,
                      track_pool_, rng_, entities_, interaction_bus_, event_bus_, visuals);
        }
    }

    // Make newly launched missiles visible on next phase barrier
    entities_.flush_pending_spawns();

    // ------------------------------------------------------------------
    // PHASE 5: Deterministically Sorted Interactions & Vulnerability Damage
    // ------------------------------------------------------------------
    auto packets = interaction_bus_.drain_sorted();
    for (const auto& pkt : packets) {
        Entity* tgt = entities_.find(pkt.target_entity_id);
        if (!tgt || !tgt->damage_model) continue;
        const DamageLevel before = tgt->damage_level;
        tgt->damage_model->apply_interaction(*tgt, pkt, rng_, event_bus_);
        tgt->damage_level = tgt->damage_model->damage_level();
        tgt->killed_component = tgt->damage_model->killed_component();

        if (tgt->damage_level != before) {
            if (tgt->mover) {
                tgt->mover->on_damage_state_changed(tgt->damage_level, tgt->killed_component);
                tgt->state_tag = tgt->mover->state_tag();
            }
            if (static_cast<int>(tgt->damage_level) >= static_cast<int>(DamageLevel::L2_MISSION_KILL)) {
                primary_effector_ = pkt.effector_id;
            }
        }
        if (pkt.miss_distance_m >= 0.0 && (best_miss_m_ < 0.0 || pkt.miss_distance_m < best_miss_m_)) {
            best_miss_m_ = pkt.miss_distance_m;
        }
    }

    // Passive thermal cooling / state updates on damage models
    for (Entity* e : entities_.all_sorted()) {
        if (e->damage_model) {
            const DamageLevel before = e->damage_level;
            e->damage_model->passive_step(*e, kBaseStepUs, env_);
            e->damage_level = e->damage_model->damage_level();
            if (e->damage_level != before && e->mover) {
                e->mover->on_damage_state_changed(e->damage_level, e->damage_model->killed_component());
                e->state_tag = e->mover->state_tag();
            }
        }
    }

    // Drain events and update KPI counters
    auto step_events = event_bus_.drain();
    for (const auto& ev : step_events) {
        if (ev.category == "DETECT" && !detected_) {
            detected_ = true;
            detect_time_s_ = us_to_sec(ev.timestamp_us);
            detect_range_m_ = ev.data.value("range_m", -1.0);
        } else if (ev.category == "TRACK_LOCK") {
            if (!detected_) {
                detected_ = true;
                detect_time_s_ = us_to_sec(ev.timestamp_us);
                detect_range_m_ = ev.data.value("range_m", -1.0);
            }
            if (!tracked_) {
                tracked_ = true;
                track_lock_time_s_ = us_to_sec(ev.timestamp_us);
            }
        } else if (ev.category == "TRACK_BREAK") {
            eo_track_breaks_++;
        } else if (ev.category == "EO_BG_SAMPLE") {
            if (ev.data.value("medium", "") == "SKY") eo_sky_bg_samples_++;
            else eo_mountain_bg_samples_++;
        } else if (ev.category == "LAUNCH" || ev.category == "ENGAGE") {
            if (!detected_) {
                detected_ = true;
                detect_time_s_ = us_to_sec(ev.timestamp_us);
                detect_range_m_ = ev.data.value("range_m", -1.0);
            }
            if (!tracked_) {
                tracked_ = true;
                track_lock_time_s_ = us_to_sec(ev.timestamp_us);
            }
            if (!engaged_) {
                engaged_ = true;
                first_engage_time_s_ = us_to_sec(ev.timestamp_us);
            }
            if (ev.category == "LAUNCH" && ev.data.value("kind", "") == "missile") missiles_fired_++;
            if (Entity* actor = entities_.find(ev.actor_id); actor && actor->decision_maker) {
                actor->decision_maker->notify_engagement_event(
                    ev.data.value("track_id", TrackId{0}),
                    ev.data.value("effector_id", std::string()),
                    ev.timestamp_us,
                    ev.category);
            }
        } else if (ev.category == "BDA_CEASEFIRE") {
            bda_ceasefire_count_++;
        } else if (ev.category == "KILL" && kill_time_s_ < 0.0) {
            kill_time_s_ = us_to_sec(ev.timestamp_us);
        }
        if (adapter_) adapter_->publish_event(ev);
    }

    check_termination();

    // ------------------------------------------------------------------
    // PHASE 6: Tiered Telemetry & CZML Recording
    // ------------------------------------------------------------------
    TelemetryFrame frame;
    const bool need_full_frame = (detail_level_ == DetailLevel::FULL && (tick_count_ % 4 == 0 || finished_ || !step_events.empty()));
    const bool need_fast_frame = (detail_level_ == DetailLevel::FAST && (tick_count_ % 10 == 0 || finished_ || !step_events.empty()));
    if (need_full_frame || need_fast_frame) {
        frame = build_telemetry_frame(step_events, visuals);
        if (adapter_) adapter_->publish_frame(frame);
    }

    if (record_czml_ && (tick_count_ % 5 == 0 || finished_ || !step_events.empty())) {
        TelemetryFrame cf = (detail_level_ == DetailLevel::HEADLESS)
                                ? build_telemetry_frame(step_events, {})
                                : frame;
        if (cf.entities.empty()) cf = build_telemetry_frame(step_events, {});
        czml_samples_.push_back(CzmlSampleRecord{sim_time_us_, cf.entities, cf.visuals, step_events});
    }

    return frame;
}

void SimEngine::check_termination() {
    if (sim_time_us_ >= max_duration_us_) {
        finished_ = true;
        finish_reason_ = "TIMEOUT";
        return;
    }

    int red_uav_total = 0;
    int red_uav_active = 0;
    bool any_crashed = false;
    bool any_mission_kill = false;

    for (const Entity* e : entities_.all_sorted()) {
        if (e->role == "uav" && e->faction == "red") {
            red_uav_total++;
            if (e->damage_level == DamageLevel::L3_CATASTROPHIC_KILL && !e->alive) {
                any_crashed = true;
                continue;
            }
            if (e->damage_level == DamageLevel::L2_MISSION_KILL) {
                any_mission_kill = true;
                if (e->state_tag == "RTH_COMPLETE" || e->state_tag == "LANDED" ||
                    e->state_tag == "HOVER_TIMEOUT") {
                    continue;
                }
            }
            if (e->alive) {
                red_uav_active++;
            }
        }
    }

    if (red_uav_total > 0 && red_uav_active == 0) {
        finished_ = true;
        if (any_crashed) finish_reason_ = "TARGET_DESTROYED";
        else if (any_mission_kill) finish_reason_ = "TARGET_NEUTRALIZED";
        else finish_reason_ = "ALL_TARGETS_RESOLVED";
    }
}

TelemetryFrame SimEngine::build_telemetry_frame(const std::vector<SimEvent>& step_events,
                                                const std::vector<VisualPrimitive>& visuals) {
    TelemetryFrame frame;
    frame.scenario_epoch_utc = epoch_utc_;
    frame.sim_time_us = sim_time_us_;
    frame.time_scale = time_scale_;
    frame.detail_level = detail_level_;
    frame.finished = finished_;
    frame.finish_reason = finish_reason_;
    frame.events = step_events;

    if (detail_level_ == DetailLevel::FULL) {
        frame.visuals = visuals;
    }

    for (const Entity* e : entities_.all_sorted()) {
        EntityPoseSample ps;
        ps.id = e->id;
        ps.name = e->name;
        ps.role = e->role;
        ps.faction = e->faction;
        ps.model_id = e->model_id;
        ps.glb_asset = e->glb_asset;
        ps.mesh_axis_fix = e->mesh_axis_fix;
        ps.enu_pos = e->transform.pos;
        ps.vel_enu = e->transform.vel;
        ps.lla = world_->coord_frame().enu_to_lla(e->transform.pos);
        ps.orientation = e->transform.orientation;
        ps.hpr_deg = CoordinateFrame::quat_to_hpr_deg(e->transform.orientation);
        ps.damage_level = e->damage_level;
        ps.state_tag = e->state_tag;
        ps.alive = e->alive;
        if (detail_level_ == DetailLevel::FULL && e->damage_model) {
            ps.components_health = e->damage_model->component_health_json();
        }
        frame.entities.push_back(std::move(ps));
    }

    // Aggregate concise HUD stats: prefer EO/IR for background/jitter and highest BDA severity
    int active_tracks = 0;
    std::string bg_medium = "SKY";
    bool have_eoir = false;
    double eo_jitter_mrad = 0.0;
    ObservedBdaState best_bda = ObservedBdaState::ALIVE;
    for (const auto& tr : track_pool_) {
        if (tr.confirmed) {
            active_tracks++;
            if (static_cast<int>(tr.observed_bda) > static_cast<int>(best_bda)) {
                best_bda = tr.observed_bda;
            }
            if (tr.sensor_type == "eoir") {
                have_eoir = true;
                bg_medium = to_string(tr.background_medium);
                eo_jitter_mrad = tr.ang_jitter_rad * 1000.0;
            } else if (!have_eoir) {
                bg_medium = to_string(tr.background_medium);
                eo_jitter_mrad = tr.ang_jitter_rad * 1000.0;
            }
        }
    }
    frame.hud_stats = {
        {"active_tracks", active_tracks},
        {"missiles_fired", missiles_fired_},
        {"bda_state", to_string(best_bda)},
        {"background_medium", bg_medium},
        {"eo_jitter_mrad", eo_jitter_mrad},
        {"best_miss_m", best_miss_m_}
    };
    return frame;
}

TrialMetrics SimEngine::run_to_completion(int trial_index) {
    while (!finished_) {
        step_once();
    }
    return collect_metrics(trial_index);
}

TrialMetrics SimEngine::collect_metrics(int trial_index) const {
    TrialMetrics m;
    m.trial_index = trial_index;
    m.trial_seed = seed_;
    m.attack_azimuth_deg = attack_azimuth_deg_;
    m.uav_start_alt_agl_m = uav_start_alt_agl_m_;
    m.wind_speed_mps = wind_speed_mps_;

    m.detected = detected_;
    m.tracked = tracked_;
    m.engaged = engaged_;
    m.detect_time_s = detect_time_s_;
    m.detect_range_m = detect_range_m_;
    m.track_lock_time_s = track_lock_time_s_;
    m.first_engage_time_s = first_engage_time_s_;
    m.kill_time_s = kill_time_s_;
    m.sim_duration_s = us_to_sec(sim_time_us_);
    m.miss_distance_m = best_miss_m_;
    m.closest_approach_m = (closest_approach_m_ < 1e8) ? closest_approach_m_ : -1.0;
    m.min_dist_to_asset_m = (min_dist_to_asset_m_ < 1e8) ? min_dist_to_asset_m_ : -1.0;
    m.missiles_fired = missiles_fired_;
    m.bda_ceasefire_count = bda_ceasefire_count_;
    m.eo_mountain_bg_samples = eo_mountain_bg_samples_;
    m.eo_sky_bg_samples = eo_sky_bg_samples_;
    m.eo_track_breaks = eo_track_breaks_;
    m.primary_effector = primary_effector_;
    m.finish_reason = finish_reason_;

    DamageLevel max_dmg = DamageLevel::L0_NONE;
    for (const Entity* e : entities_.all_sorted()) {
        if (e->role == "uav" && e->faction == "red") {
            if (static_cast<int>(e->damage_level) >= static_cast<int>(max_dmg)) {
                max_dmg = e->damage_level;
                if (!e->killed_component.empty()) m.killed_component = e->killed_component;
            }
        }
    }
    m.max_damage_level = max_dmg;
    return m;
}

nlohmann::json SimEngine::export_czml() const {
    return CzmlExporter::build_czml(scenario_name_, epoch_utc_, sim_time_us_, czml_samples_);
}

MonteCarloSummary MonteCarloRunner::run(
    const PluginRegistry& registry,
    ScenarioAssemblerFn assembler,
    std::shared_ptr<const ISpatialWorld> world,
    const nlohmann::json& scenario_config,
    const nlohmann::json& catalog_map,
    const MonteCarloConfig& mc_config,
    std::function<void(int completed, int total)> progress_cb,
    std::atomic<bool>* cancel_flag) {
    const auto t0 = std::chrono::steady_clock::now();
    const int n_trials = std::max(1, mc_config.num_trials);
    const int n_threads = std::clamp(mc_config.num_threads, 1, std::max(1, n_trials));

    MonteCarloSummary summary;
    summary.total_trials = n_trials;
    summary.master_seed = mc_config.master_seed;
    summary.trials.resize(static_cast<size_t>(n_trials));

    std::atomic<int> next_idx{0};
    std::atomic<int> completed{0};
    std::mutex cb_mtx;

    auto worker = [&]() {
        while (true) {
            if (cancel_flag && cancel_flag->load()) break;
            const int idx = next_idx.fetch_add(1);
            if (idx >= n_trials) break;

            const uint64_t trial_seed = DeterministicRng::derive_seed(mc_config.master_seed, static_cast<uint64_t>(idx), 0xC0FFEEULL);
            DeterministicRng prng(DeterministicRng::derive_seed(trial_seed, 1, 7));

            double pert_az = 0.0;
            double pert_alt = 0.0;
            double pert_wind = 0.0;
            nlohmann::json trial_cfg = apply_scenario_perturbations(
                scenario_config, catalog_map, mc_config.perturbations, prng,
                pert_az, pert_alt, pert_wind);

            SimEngine eng(registry, world);
            eng.set_assembler(assembler);
            eng.set_detail_level(DetailLevel::HEADLESS);
            eng.set_record_czml(false);
            eng.load_scenario(trial_cfg, catalog_map, trial_seed);
            TrialMetrics m = eng.run_to_completion(idx);
            m.attack_azimuth_deg = pert_az;
            m.wind_speed_mps = pert_wind;
            summary.trials[static_cast<size_t>(idx)] = std::move(m);

            const int done = completed.fetch_add(1) + 1;
            if (progress_cb && (done % std::max(1, n_trials / 50) == 0 || done == n_trials)) {
                std::lock_guard<std::mutex> lock(cb_mtx);
                progress_cb(done, n_trials);
            }
        }
    };

    std::vector<std::jthread> pool;
    pool.reserve(static_cast<size_t>(n_threads));
    for (int i = 0; i < n_threads; ++i) pool.emplace_back(worker);
    pool.clear();  // joins all std::jthreads

    // Aggregate metrics
    int c_det = 0, c_trk = 0, c_eng = 0, c_miss_kill = 0, c_hard_kill = 0;
    double sum_det_r = 0.0, sum_det_t = 0.0, sum_eng_t = 0.0, sum_kill_t = 0.0, sum_miss = 0.0, sum_msl = 0.0;
    int n_det_r = 0, n_det_t = 0, n_eng_t = 0, n_kill_t = 0, n_miss = 0;
    std::map<std::string, int> comp_counts;
    std::map<std::string, int> dmg_counts{
        {"L0_NONE", 0}, {"L1_DEGRADED", 0}, {"L2_MISSION_KILL", 0}, {"L3_CATASTROPHIC_KILL", 0}
    };

    struct AzBin { int total{0}; int killed{0}; };
    AzBin bins[8];

    for (const auto& t : summary.trials) {
        if (t.detected) {
            c_det++;
            if (t.detect_range_m >= 0.0) { sum_det_r += t.detect_range_m; n_det_r++; }
            if (t.detect_time_s >= 0.0) { sum_det_t += t.detect_time_s; n_det_t++; }
        }
        if (t.tracked) c_trk++;
        if (t.engaged) {
            c_eng++;
            if (t.first_engage_time_s >= 0.0) { sum_eng_t += t.first_engage_time_s; n_eng_t++; }
        }
        if (static_cast<int>(t.max_damage_level) >= static_cast<int>(DamageLevel::L2_MISSION_KILL)) c_miss_kill++;
        if (t.max_damage_level == DamageLevel::L3_CATASTROPHIC_KILL) c_hard_kill++;
        if (t.kill_time_s >= 0.0) { sum_kill_t += t.kill_time_s; n_kill_t++; }
        if (t.miss_distance_m >= 0.0) { sum_miss += t.miss_distance_m; n_miss++; }
        sum_msl += t.missiles_fired;

        dmg_counts[to_string(t.max_damage_level)]++;
        if (!t.killed_component.empty()) comp_counts[t.killed_component]++;

        int bin_idx = static_cast<int>(std::fmod(std::fmod(t.attack_azimuth_deg, 360.0) + 360.0, 360.0) / 45.0);
        bin_idx = std::clamp(bin_idx, 0, 7);
        bins[bin_idx].total++;
        if (static_cast<int>(t.max_damage_level) >= static_cast<int>(DamageLevel::L2_MISSION_KILL)) {
            bins[bin_idx].killed++;
        }
    }

    const double dn = static_cast<double>(n_trials);
    summary.pd = c_det / dn;
    summary.p_track = c_trk / dn;
    summary.p_engage = c_eng / dn;
    summary.pk_mission = c_miss_kill / dn;
    summary.pk_hard = c_hard_kill / dn;
    summary.mean_detect_range_m = n_det_r ? sum_det_r / n_det_r : -1.0;
    summary.mean_detect_time_s = n_det_t ? sum_det_t / n_det_t : -1.0;
    summary.mean_engage_time_s = n_eng_t ? sum_eng_t / n_eng_t : -1.0;
    summary.mean_kill_time_s = n_kill_t ? sum_kill_t / n_kill_t : -1.0;
    summary.mean_miss_distance_m = n_miss ? sum_miss / n_miss : -1.0;
    summary.mean_missiles_fired = sum_msl / dn;

    for (const auto& [k, v] : comp_counts) summary.component_kills[k] = v;
    for (const auto& [k, v] : dmg_counts) summary.damage_distribution[k] = v;

    for (int i = 0; i < 8; ++i) {
        summary.azimuth_bins.push_back({
            {"sector", std::to_string(i * 45) + "-" + std::to_string((i + 1) * 45) + "°"},
            {"center_deg", i * 45 + 22.5},
            {"total", bins[i].total},
            {"killed", bins[i].killed},
            {"pk", bins[i].total > 0 ? static_cast<double>(bins[i].killed) / bins[i].total : 0.0}
        });
    }

    const auto t1 = std::chrono::steady_clock::now();
    summary.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return summary;
}

}  // namespace sim_core
