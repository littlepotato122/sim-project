#include "cuas/cuas_plugin.hpp"

#include "sim_core/decision.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace cuas {

using namespace sim_core;

bool ray_intersect_aabb(const Vec3& origin, const Vec3& dir,
                        const Aabb& box, double max_t, double& out_t) {
    double tmin = 0.0;
    double tmax = max_t;
    for (int i = 0; i < 3; ++i) {
        if (std::abs(dir[i]) < 1e-12) {
            if (origin[i] < box.min[i] || origin[i] > box.max[i]) return false;
            continue;
        }
        double t1 = (box.min[i] - origin[i]) / dir[i];
        double t2 = (box.max[i] - origin[i]) / dir[i];
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) return false;
    }
    if (tmin < 0.0) return false;
    out_t = tmin;
    return true;
}

namespace {

// ---------------------------------------------------------------------------
// Micro-Missile Launcher Effector (spawns live RK4-guided MissileEntity)
// ---------------------------------------------------------------------------
class MicroMissileLauncherEffector : public IEffector {
public:
    MicroMissileLauncherEffector(std::string id, nlohmann::json params)
        : id_(std::move(id)), params_(std::move(params)) {
        ammo_ = params_.value("ammo", 4);
        min_range_m_ = params_.value("min_range_m", 120.0);
        max_range_m_ = params_.value("max_range_m", 2500.0);
        launch_delay_s_ = params_.value("launch_delay_s", 0.35);
        reengage_cooldown_s_ = params_.value("reengage_cooldown_s", 2.2);
        launch_speed_mps_ = params_.value("launch_speed_mps", 45.0);
        priority_ = params_.value("priority", 2);
    }

    std::string effector_id() const override { return id_; }
    std::string type_name() const override { return "micro_missile"; }

    EffectorStatus status() const override {
        EffectorStatus st;
        st.effector_id = id_;
        st.effector_type = "micro_missile";
        st.priority = priority_;
        st.min_range_m = min_range_m_;
        st.max_range_m = max_range_m_;
        st.ammo_remaining = ammo_;
        st.max_channels = 1;
        st.cooldown_remaining_s = std::max(0.0, cooldown_rem_s_);
        st.ready = (ammo_ > 0 && cooldown_rem_s_ <= 0.0);
        if (assigned_track_ != 0) st.assigned_tracks.push_back(assigned_track_);
        return st;
    }

    void apply_order(const EngagementOrder& order) override {
        if (order.action == EngagementOrder::Action::CEASE_FIRE) {
            if (fired_count_ > 0 && order.target_track_id != 0 &&
                !ceasefire_tracks_.count(order.target_track_id)) {
                pending_ceasefire_tracks_.push_back(order.target_track_id);
            }
            ceasefire_tracks_.insert(order.target_track_id);
            if (order.target_track_id == 0 || order.target_track_id == assigned_track_) {
                assigned_track_ = 0;
                order_active_ = false;
                pending_delay_s_ = 0.0;
            }
            return;
        }
        if (order.action == EngagementOrder::Action::HOLD_FIRE) {
            order_active_ = false;
            pending_delay_s_ = 0.0;
            return;
        }
        if (order.action == EngagementOrder::Action::ENGAGE ||
            order.action == EngagementOrder::Action::RE_ENGAGE) {
            if (ceasefire_tracks_.count(order.target_track_id)) return;
            if (!order_active_ || assigned_track_ != order.target_track_id) {
                assigned_track_ = order.target_track_id;
                order_active_ = true;
                pending_delay_s_ = launch_delay_s_;
            }
        }
    }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState&,
              const EntityManager& snapshot,
              const std::vector<TrackState>& tracks,
              DeterministicRng&,
              EntityManager& world_entities,
              InteractionBus&,
              EventBus& events,
              std::vector<VisualPrimitive>&) override {
        for (TrackId tid : pending_ceasefire_tracks_) {
            EntityId eid = 0;
            for (const auto& t : tracks) {
                if (t.track_id == tid) { eid = t.associated_entity_id; break; }
            }
            if (eid != 0 && ceasefire_logged_entities_.insert(eid).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, eid,
                    id_ + " 依据传感器观测毁伤停火",
                    {{"effector_id", id_}, {"track_id", tid}}
                });
            }
        }
        pending_ceasefire_tracks_.clear();

        const double dt = us_to_sec(dt_us);
        if (cooldown_rem_s_ > 0.0) cooldown_rem_s_ = std::max(0.0, cooldown_rem_s_ - dt);

        if (!order_active_ || ammo_ <= 0 || cooldown_rem_s_ > 0.0) return;

        const TrackState* tr = nullptr;
        for (const auto& t : tracks) {
            if (t.track_id == assigned_track_) { tr = &t; break; }
        }
        if (!tr || tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED) {
            if (tr && tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED &&
                ceasefire_logged_entities_.insert(tr->associated_entity_id).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, tr->associated_entity_id,
                    id_ + " 依据传感器观测毁伤停火",
                    {{"effector_id", id_}, {"track_id", tr->track_id}}
                });
            }
            order_active_ = false;
            assigned_track_ = 0;
            return;
        }

        const double range = (tr->pos_enu - self.transform.pos).norm();
        if (range < min_range_m_ || range > max_range_m_) return;

        // Do not launch blindly through mountain/building right in front of launcher
        if (!world.has_line_of_sight(self.transform.pos + Vec3(0, 0, 1.5), tr->pos_enu)) return;

        pending_delay_s_ -= dt;
        if (pending_delay_s_ > 0.0) return;

        const EntitySnapshot* tgt = snapshot.find_snapshot(tr->associated_entity_id);
        if (!tgt || !tgt->alive) {
            order_active_ = false;
            return;
        }

        // Launch slightly lofted toward predicted intercept
        const Vec3 launch_pos = self.transform.pos + Vec3(0.0, 0.0, 2.2);
        Vec3 dir = (tr->pos_enu - launch_pos).normalized();
        dir = (dir + Vec3(0.0, 0.0, 0.25)).normalized();
        const Vec3 launch_vel = self.transform.vel + dir * launch_speed_mps_;

        nlohmann::json mp = params_;
        mp["missile_name"] = params_.value("name", "微型拦截导弹") + " #" + std::to_string(++fired_count_);
        auto missile = spawn_micro_missile_entity(
            self.id, id_, launch_pos, launch_vel, tgt->id, tr->pos_enu, mp);
        const EntityId mid = world_entities.queue_spawn(std::move(missile)).id;

        ammo_--;
        cooldown_rem_s_ = reengage_cooldown_s_;
        order_active_ = false;

        events.emit(SimEvent{
            t_us, "LAUNCH", self.id, tgt->id,
            self.name + " 发射微型拦截导弹 #" + std::to_string(fired_count_) +
                " (目标距离 " + std::to_string(static_cast<int>(range)) + " m, 余弹 " + std::to_string(ammo_) + ")",
            {{"kind", "missile"}, {"effector_id", id_}, {"track_id", tr->track_id},
             {"missile_entity_id", mid}, {"range_m", range}, {"ammo_remaining", ammo_}}
        });
    }

private:
    std::string id_;
    nlohmann::json params_;
    int ammo_{4};
    int priority_{2};
    int fired_count_{0};
    double min_range_m_{120.0};
    double max_range_m_{2500.0};
    double launch_delay_s_{0.35};
    double reengage_cooldown_s_{2.2};
    double launch_speed_mps_{45.0};
    double cooldown_rem_s_{0.0};
    double pending_delay_s_{0.0};
    TrackId assigned_track_{0};
    bool order_active_{false};
    std::vector<TrackId> pending_ceasefire_tracks_;
    std::set<EntityId> ceasefire_logged_entities_;
    std::set<TrackId> ceasefire_tracks_;
};

// ---------------------------------------------------------------------------
// High-Energy Laser (HEL) Effector
// Atmospheric extinction + M^2 diffraction + coupled EO tracking jitter + building occlusion
// ---------------------------------------------------------------------------
class LaserHelEffector : public IEffector {
public:
    LaserHelEffector(std::string id, nlohmann::json params)
        : id_(std::move(id)), params_(std::move(params)) {
        power_w_ = params_.value("power_w", 10000.0);
        wavelength_m_ = params_.value("wavelength_m", 1.064e-6);
        aperture_d_m_ = params_.value("aperture_d_m", 0.14);
        m2_ = params_.value("beam_quality_m2", 1.4);
        min_range_m_ = params_.value("min_range_m", 30.0);
        max_range_m_ = params_.value("max_range_m", 1600.0);
        base_jitter_rad_ = params_.value("base_jitter_mrad", 0.10) * 1e-3;
        priority_ = params_.value("priority", 1);
    }

    std::string effector_id() const override { return id_; }
    std::string type_name() const override { return "laser_hel"; }

    EffectorStatus status() const override {
        EffectorStatus st;
        st.effector_id = id_;
        st.effector_type = "laser_hel";
        st.priority = priority_;
        st.min_range_m = min_range_m_;
        st.max_range_m = max_range_m_;
        st.ammo_remaining = -1;
        st.max_channels = 1;
        st.ready = true;
        if (assigned_track_ != 0) st.assigned_tracks.push_back(assigned_track_);
        return st;
    }

    void apply_order(const EngagementOrder& order) override {
        if (order.action == EngagementOrder::Action::CEASE_FIRE) {
            if (first_fired_ && order.target_track_id != 0 &&
                !ceasefire_tracks_.count(order.target_track_id)) {
                pending_ceasefire_tracks_.push_back(order.target_track_id);
            }
            ceasefire_tracks_.insert(order.target_track_id);
            if (order.target_track_id == assigned_track_ || order.target_track_id == 0) {
                active_ = false;
                assigned_track_ = 0;
            }
            return;
        }
        if (order.action == EngagementOrder::Action::HOLD_FIRE) {
            active_ = false;
            return;
        }
        if (ceasefire_tracks_.count(order.target_track_id)) return;
        assigned_track_ = order.target_track_id;
        active_ = true;
    }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState& env,
              const EntityManager& snapshot,
              const std::vector<TrackState>& tracks,
              DeterministicRng& rng,
              EntityManager&,
              InteractionBus& interactions,
              EventBus& events,
              std::vector<VisualPrimitive>& visuals) override {
        for (TrackId tid : pending_ceasefire_tracks_) {
            EntityId eid = 0;
            for (const auto& t : tracks) {
                if (t.track_id == tid) { eid = t.associated_entity_id; break; }
            }
            if (eid != 0 && ceasefire_logged_entities_.insert(eid).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, eid,
                    id_ + " 激光武器依据观测毁伤停光",
                    {{"effector_id", id_}, {"track_id", tid}}
                });
            }
        }
        pending_ceasefire_tracks_.clear();

        if (!active_) return;
        const TrackState* tr = nullptr;
        for (const auto& t : tracks) {
            if (t.track_id == assigned_track_) { tr = &t; break; }
        }
        if (!tr || tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED) {
            if (tr && tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED &&
                ceasefire_logged_entities_.insert(tr->associated_entity_id).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, tr->associated_entity_id,
                    id_ + " 激光武器依据观测毁伤停光",
                    {{"effector_id", id_}, {"track_id", tr->track_id}}
                });
            }
            active_ = false;
            return;
        }

        const EntitySnapshot* tgt = snapshot.find_snapshot(tr->associated_entity_id);
        if (!tgt || !tgt->alive) return;

        const Vec3 origin = self.transform.pos + Vec3(0.0, 0.0, 1.5);
        const Vec3 delta = tgt->transform.pos - origin;
        const double R = delta.norm();
        if (R < min_range_m_ || R > max_range_m_) return;

        const Vec3 dir = delta / R;
        // 3D terrain & urban building BVH occlusion strictly interrupts laser beam
        const RayHit occ = world.raycast(origin, dir, R - 0.3);
        if (occ.hit) {
            if (!last_occluded_) {
                last_occluded_ = true;
                events.emit(SimEvent{
                    t_us, "INFO", self.id, tgt->id,
                    self.name + " 激光光路被" + (occ.medium == RayMedium::BUILDING ? "建筑物" : "地形") + "遮挡中断",
                    {{"object_id", occ.object_id}, {"range_m", occ.distance_m}}
                });
            }
            visuals.push_back(VisualPrimitive{
                "LASER_BEAM", self.id, tgt->id, origin, occ.point,
                occ.distance_m, 0.0, 0.2, "#94a3b8", "LASER BLOCKED"
            });
            return;
        }
        last_occluded_ = false;

        if (!first_fired_) {
            first_fired_ = true;
            events.emit(SimEvent{
                t_us, "ENGAGE", self.id, tgt->id,
                self.name + " 开启高能激光持续照射 (距离 " + std::to_string(static_cast<int>(R)) + " m)",
                {{"kind", "laser_hel"}, {"effector_id", id_}, {"track_id", tr->track_id}, {"range_m", R}}
            });
        }

        // Beer-Lambert atmospheric extinction at 1.064 um based on visibility
        const double alpha = (3.912 / std::max(50.0, env.visibility_km * 1000.0)) * 0.42;
        const double tau = std::exp(-alpha * R);

        // Couple directly with per-target EO tracker angular jitter
        double eo_jitter = self.properties.value("eo_jitter_rad", base_jitter_rad_);
        const std::string tgt_key = std::to_string(tgt->id);
        if (self.properties.contains("eo_jitter_by_target") &&
            self.properties["eo_jitter_by_target"].contains(tgt_key)) {
            eo_jitter = self.properties["eo_jitter_by_target"][tgt_key].get<double>();
        }
        const double eff_jitter = std::max(base_jitter_rad_, eo_jitter);

        const double w_diff = (m2_ * wavelength_m_ * R) / std::max(0.02, aperture_d_m_);
        const double w_jitter = R * eff_jitter;
        const double spot_radius_m = std::max(0.015, std::hypot(w_diff, w_jitter));
        const double spot_area_cm2 = kPi * (spot_radius_m * 100.0) * (spot_radius_m * 100.0);
        const double irradiance_w_cm2 = (power_w_ * tau) / std::max(1.0, spot_area_cm2);

        // Intersect jittered beam ray with UAV BODY-frame component AABBs (jitter orthogonal to ray_local_dir)
        const Quat inv_q = tgt->transform.orientation.normalized().inverse();
        const Vec3 ray_local_dir = (inv_q * dir).normalized();
        const Vec3 ref_axis = (std::abs(ray_local_dir.z()) < 0.9) ? Vec3::UnitZ() : Vec3::UnitY();
        const Vec3 ortho_u = ray_local_dir.cross(ref_axis).normalized();
        const Vec3 ortho_v = ray_local_dir.cross(ortho_u).normalized();
        const Vec3 jitter_offset_body = ortho_u * rng.normal(0.0, w_jitter * 0.35) +
                                        ortho_v * rng.normal(0.0, w_jitter * 0.35);
        const Vec3 ray_local_origin = inv_q * (origin - tgt->transform.pos) + jitter_offset_body;

        std::string hit_comp = "airframe";
        double best_t = 1e9;
        for (const auto& [cid, box] : tgt->component_boxes_body) {
            double hit_t = 0.0;
            if (ray_intersect_aabb(ray_local_origin, ray_local_dir, box, R + 5.0, hit_t)) {
                if (hit_t < best_t) {
                    best_t = hit_t;
                    hit_comp = cid;
                }
            }
        }
        // Fallback probabilistic projection if beam spot covers small components
        if (best_t > 1e8) {
            const double u = rng.uniform01();
            if (u < 0.35) hit_comp = "battery";
            else if (u < 0.65) hit_comp = "propulsion";
            else if (u < 0.85) hit_comp = "flight_controller";
            else hit_comp = "payload_airframe";
        }

        const double dt = us_to_sec(dt_us);
        InteractionPacket pkt;
        pkt.timestamp_us = t_us;
        pkt.effector_entity_id = self.id;
        pkt.effector_id = id_;
        pkt.target_entity_id = tgt->id;
        pkt.effect_type = EffectType::THERMAL_DEPOSIT;
        pkt.component_id = hit_comp;
        pkt.payload = {
            {"irradiance_w_cm2", irradiance_w_cm2},
            {"energy_j_cm2", irradiance_w_cm2 * dt},
            {"dt_s", dt},
            {"spot_radius_m", spot_radius_m},
            {"tau", tau},
            {"range_m", R}
        };
        interactions.push(std::move(pkt));

        visuals.push_back(VisualPrimitive{
            "LASER_BEAM", self.id, tgt->id, origin, tgt->transform.pos,
            R, 0.0, 0.2, "#ef4444", "HEL " + std::to_string(static_cast<int>(irradiance_w_cm2)) + " W/cm2"
        });
    }

private:
    std::string id_;
    nlohmann::json params_;
    double power_w_{10000.0};
    double wavelength_m_{1.064e-6};
    double aperture_d_m_{0.14};
    double m2_{1.4};
    double min_range_m_{30.0};
    double max_range_m_{1600.0};
    double base_jitter_rad_{0.0001};
    int priority_{1};

    TrackId assigned_track_{0};
    bool active_{false};
    bool first_fired_{false};
    bool last_occluded_{false};
    std::vector<TrackId> pending_ceasefire_tracks_;
    std::set<EntityId> ceasefire_logged_entities_;
    std::set<TrackId> ceasefire_tracks_;
};

// ---------------------------------------------------------------------------
// RF Jammer Soft-Kill Effector (J/S link budget + building diffraction loss)
// ---------------------------------------------------------------------------
class RfJammerEffector : public IEffector {
public:
    RfJammerEffector(std::string id, nlohmann::json params)
        : id_(std::move(id)), params_(std::move(params)) {
        eirp_dbm_ = params_.value("eirp_dbm", 52.0);
        freq_ghz_ = params_.value("freq_ghz", 2.45);
        ctrl_link_eirp_dbm_ = params_.value("ctrl_link_eirp_dbm", 27.0);
        ctrl_link_range_m_ = params_.value("ctrl_link_range_m", 1500.0);
        building_loss_db_ = params_.value("building_diffraction_loss_db", 16.0);
        js_threshold_db_ = params_.value("js_threshold_db", 10.0);
        min_range_m_ = params_.value("min_range_m", 10.0);
        max_range_m_ = params_.value("max_range_m", 2200.0);
        soft_kill_mode_ = params_.value("soft_kill_mode", std::string("HOVER_LOST_LINK"));
        priority_ = params_.value("priority", 0);
    }

    std::string effector_id() const override { return id_; }
    std::string type_name() const override { return "rf_jammer"; }

    EffectorStatus status() const override {
        EffectorStatus st;
        st.effector_id = id_;
        st.effector_type = "rf_jammer";
        st.priority = priority_;
        st.min_range_m = min_range_m_;
        st.max_range_m = max_range_m_;
        st.ammo_remaining = -1;
        st.max_channels = 1;
        st.ready = true;
        if (assigned_track_ != 0) st.assigned_tracks.push_back(assigned_track_);
        return st;
    }

    void apply_order(const EngagementOrder& order) override {
        if (order.action == EngagementOrder::Action::CEASE_FIRE) {
            if (first_engaged_ && order.target_track_id != 0 &&
                !ceasefire_tracks_.count(order.target_track_id)) {
                pending_ceasefire_tracks_.push_back(order.target_track_id);
            }
            ceasefire_tracks_.insert(order.target_track_id);
            if (order.target_track_id == assigned_track_ || order.target_track_id == 0) {
                active_ = false;
                assigned_track_ = 0;
            }
            return;
        }
        if (order.action == EngagementOrder::Action::HOLD_FIRE) {
            active_ = false;
            return;
        }
        if (ceasefire_tracks_.count(order.target_track_id)) return;
        assigned_track_ = order.target_track_id;
        active_ = true;
    }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState&,
              const EntityManager& snapshot,
              const std::vector<TrackState>& tracks,
              DeterministicRng&,
              EntityManager&,
              InteractionBus& interactions,
              EventBus& events,
              std::vector<VisualPrimitive>& visuals) override {
        for (TrackId tid : pending_ceasefire_tracks_) {
            EntityId eid = 0;
            for (const auto& t : tracks) {
                if (t.track_id == tid) { eid = t.associated_entity_id; break; }
            }
            if (eid != 0 && ceasefire_logged_entities_.insert(eid).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, eid,
                    id_ + " 射频干扰站依据观测毁伤停机",
                    {{"effector_id", id_}, {"track_id", tid}}
                });
            }
        }
        pending_ceasefire_tracks_.clear();

        if (!active_) return;
        const TrackState* tr = nullptr;
        for (const auto& t : tracks) {
            if (t.track_id == assigned_track_) { tr = &t; break; }
        }
        if (!tr || tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED) {
            if (tr && tr->observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED &&
                ceasefire_logged_entities_.insert(tr->associated_entity_id).second) {
                events.emit(SimEvent{
                    t_us, "BDA_CEASEFIRE", self.id, tr->associated_entity_id,
                    id_ + " 射频干扰站依据观测毁伤停机",
                    {{"effector_id", id_}, {"track_id", tr->track_id}}
                });
            }
            active_ = false;
            return;
        }
        const EntitySnapshot* tgt = snapshot.find_snapshot(tr->associated_entity_id);
        if (!tgt || !tgt->alive) return;

        const Vec3 origin = self.transform.pos + Vec3(0.0, 0.0, 2.0);
        const double R_jam = std::max(5.0, (tgt->transform.pos - origin).norm());
        if (R_jam < min_range_m_ || R_jam > max_range_m_) return;

        const double fspl_jam = 32.44 + 20.0 * std::log10(freq_ghz_ * 1000.0) + 20.0 * std::log10(R_jam * 0.001);
        const bool los = world.has_line_of_sight(origin, tgt->transform.pos);
        const double diff_loss = los ? 0.0 : building_loss_db_;
        const double j_dbm = eirp_dbm_ - fspl_jam - diff_loss;

        const double fspl_sig = 32.44 + 20.0 * std::log10(freq_ghz_ * 1000.0) +
                                20.0 * std::log10(std::max(0.1, ctrl_link_range_m_ * 0.001));
        const double s_dbm = ctrl_link_eirp_dbm_ - fspl_sig;
        const double js_db = j_dbm - s_dbm;

        if (!first_engaged_) {
            first_engaged_ = true;
            events.emit(SimEvent{
                t_us, "ENGAGE", self.id, tgt->id,
                self.name + " 开启射频压制干扰 (J/S=" + std::to_string(static_cast<int>(js_db)) + " dB)",
                {{"kind", "rf_jammer"}, {"effector_id", id_}, {"track_id", tr->track_id}, {"js_db", js_db}}
            });
        }

        InteractionPacket pkt;
        pkt.timestamp_us = t_us;
        pkt.effector_entity_id = self.id;
        pkt.effector_id = id_;
        pkt.target_entity_id = tgt->id;
        pkt.effect_type = EffectType::EM_EXPOSURE;
        pkt.component_id = "rf_gnss";
        pkt.payload = {
            {"kind", "rf_jamming"},
            {"js_db", js_db},
            {"js_threshold_db", js_threshold_db_},
            {"dt_s", us_to_sec(dt_us)},
            {"los", los},
            {"soft_kill_mode", soft_kill_mode_}
        };
        interactions.push(std::move(pkt));

        visuals.push_back(VisualPrimitive{
            "RF_RING", self.id, tgt->id, origin, tgt->transform.pos,
            std::min(R_jam, max_range_m_), 0.0, 30.0,
            js_db >= js_threshold_db_ ? "#a855f7" : "#64748b",
            "RF J/S " + std::to_string(static_cast<int>(js_db)) + " dB"
        });
    }

private:
    std::string id_;
    nlohmann::json params_;
    double eirp_dbm_{52.0};
    double freq_ghz_{2.45};
    double ctrl_link_eirp_dbm_{27.0};
    double ctrl_link_range_m_{1500.0};
    double building_loss_db_{16.0};
    double js_threshold_db_{10.0};
    double min_range_m_{10.0};
    double max_range_m_{2200.0};
    std::string soft_kill_mode_{"HOVER_LOST_LINK"};
    int priority_{0};

    TrackId assigned_track_{0};
    bool active_{false};
    bool first_engaged_{false};
    std::vector<TrackId> pending_ceasefire_tracks_;
    std::set<EntityId> ceasefire_logged_entities_;
    std::set<TrackId> ceasefire_tracks_;
};

}  // namespace

void register_effectors(PluginRegistry& registry) {
    registry.register_effector("micro_missile", [](const std::string& id, const nlohmann::json& p) {
        return std::make_unique<MicroMissileLauncherEffector>(id, p);
    });
    registry.register_effector("laser_hel", [](const std::string& id, const nlohmann::json& p) {
        return std::make_unique<LaserHelEffector>(id, p);
    });
    registry.register_effector("rf_jammer", [](const std::string& id, const nlohmann::json& p) {
        return std::make_unique<RfJammerEffector>(id, p);
    });
}

}  // namespace cuas
