#include "cuas/cuas_plugin.hpp"

#include "sim_core/coordinates.hpp"
#include <algorithm>
#include <cmath>

namespace cuas {

using namespace sim_core;

CpaResult compute_segment_cpa(const Vec3& a0, const Vec3& a1,
                              const Vec3& b0, const Vec3& b1) {
    const Vec3 r0 = a0 - b0;
    const Vec3 dr = (a1 - a0) - (b1 - b0);
    const double dr_sq = dr.squaredNorm();
    double s = 0.0;
    if (dr_sq > 1e-12) {
        s = std::clamp(-r0.dot(dr) / dr_sq, 0.0, 1.0);
    }
    CpaResult res;
    res.s = s;
    res.point_a = a0 + (a1 - a0) * s;
    res.point_b = b0 + (b1 - b0) * s;
    res.miss_distance_m = (res.point_a - res.point_b).norm();
    return res;
}

namespace {

struct MissileState {
    Vec3 pos{Vec3::Zero()};
    Vec3 vel{Vec3::Zero()};
    double mass{2.5};
};

class MissileMover : public IMover {
public:
    MissileMover(EntityId launcher_id,
                 std::string effector_id,
                 EntityId target_id,
                 const Vec3& initial_target_pos,
                 const nlohmann::json& p)
        : launcher_id_(launcher_id),
          effector_id_(std::move(effector_id)),
          target_id_(target_id),
          last_target_pos_(initial_target_pos) {
        boost_thrust_n_ = p.value("boost_thrust_n", 420.0);
        boost_time_s_ = p.value("boost_time_s", 1.2);
        sustain_thrust_n_ = p.value("sustain_thrust_n", 85.0);
        sustain_time_s_ = p.value("sustain_time_s", 3.5);
        mass_initial_kg_ = p.value("mass_initial_kg", 2.8);
        mass_burnout_kg_ = p.value("mass_burnout_kg", 1.7);
        drag_k_ = p.value("drag_k", 0.00075);  // 0.5*rho*Cd*A
        max_speed_mps_ = p.value("max_speed_mps", 420.0);
        max_lateral_g_ = p.value("max_lateral_g", 24.0);
        pn_gain_ = p.value("pn_gain", 4.0);
        seeker_fov_half_deg_ = p.value("seeker_fov_half_deg", 45.0);
        fuze_radius_m_ = p.value("fuze_radius_m", 4.5);
        lethal_radius_m_ = p.value("lethal_radius_m", 6.0);
        fragment_count_ = p.value("fragment_count", 180);
        fragment_speed_mps_ = p.value("fragment_speed_mps", 1100.0);
        max_flight_time_s_ = p.value("max_flight_time_s", 15.0);
        seeker_noise_mrad_ = p.value("seeker_noise_mrad", 0.35);
    }

    std::string type_name() const override { return "micro_missile"; }
    bool requires_substep() const override { return !detonated_; }
    EntityId target_entity_id() const override { return target_id_; }
    double last_miss_distance_m() const override { return last_miss_m_; }
    std::string state_tag() const override {
        if (detonated_) return hit_state_;
        if (flight_time_s_ < boost_time_s_) return "BOOST";
        if (flight_time_s_ < boost_time_s_ + sustain_time_s_) return "SUSTAIN";
        return "COAST";
    }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState& env,
              const EntityManager& snapshot, DeterministicRng& rng,
              EventBus& events, InteractionBus& interactions) override {
        if (detonated_ || !self.alive) return;

        const double dt = us_to_sec(dt_us);
        const Vec3 m_pos0 = self.transform.pos;
        const EntitySnapshot* tgt = snapshot.find_snapshot(target_id_);
        const Vec3 t_pos0 = tgt ? tgt->transform.pos : last_target_pos_;
        const Vec3 t_vel = tgt ? tgt->transform.vel : Vec3::Zero();
        if (tgt) last_target_pos_ = t_pos0;

        // Check seeker FOV off-boresight limit (after brief launch tip-off period)
        bool seeker_locked = (tgt != nullptr && tgt->alive);
        if (seeker_locked && flight_time_s_ > 0.35 && self.transform.vel.norm() > 5.0) {
            const Vec3 los = (t_pos0 - m_pos0).normalized();
            const Vec3 fwd = self.transform.vel.normalized();
            const double cos_ang = std::clamp(los.dot(fwd), -1.0, 1.0);
            const double ang_deg = rad_to_deg(std::acos(cos_ang));
            if (ang_deg > seeker_fov_half_deg_) {
                seeker_locked = false;
            }
        }

        // Compute commanded acceleration via 3D Augmented Proportional Navigation (PN)
        const double max_lat_a = max_lateral_g_ * kGravity;
        Vec3 a_cmd = Vec3::Zero();
        if (seeker_locked) {
            Vec3 r = t_pos0 - m_pos0;
            // Small seeker angular jitter
            if (seeker_noise_mrad_ > 0.0) {
                const double dist = r.norm();
                r += Vec3(rng.normal(0.0, 1.0), rng.normal(0.0, 1.0), rng.normal(0.0, 1.0)) *
                     (dist * seeker_noise_mrad_ * 1e-3);
            }
            const double r_sq = std::max(1.0, r.squaredNorm());
            const Vec3 v_rel = t_vel - self.transform.vel;
            const Vec3 omega_los = r.cross(v_rel) / r_sq;
            const double v_closing = -v_rel.dot(r.normalized());
            if (v_closing > 1.0) {
                const Vec3 v_hat = self.transform.vel.norm() > 1.0
                                       ? self.transform.vel.normalized()
                                       : r.normalized();
                // True PN: a_c = N * Vc * (omega_los x v_hat) + gravity compensation
                a_cmd = pn_gain_ * v_closing * (omega_los.cross(v_hat)) + Vec3(0.0, 0.0, kGravity);
            } else {
                // Pure pursuit recovery when closing speed is low
                const Vec3 dir = r.normalized();
                const Vec3 lat = dir - (self.transform.vel.norm() > 1.0
                                            ? Vec3(self.transform.vel.normalized() *
                                                   dir.dot(self.transform.vel.normalized()))
                                            : Vec3::Zero());
                a_cmd = lat.norm() > 1e-4 ? Vec3(lat.normalized() * max_lat_a) : Vec3::Zero();
            }
            if (a_cmd.norm() > max_lat_a) a_cmd = a_cmd.normalized() * max_lat_a;
        }

        // Compute RK4 state derivative at time t
        const double total_burn = boost_time_s_ + sustain_time_s_;
        auto eval_accel = [&](const MissileState& st, double ft) -> std::pair<Vec3, double> {
            double thrust = 0.0;
            double mdot = 0.0;
            const double prop_mass = std::max(0.0, mass_initial_kg_ - mass_burnout_kg_);
            if (ft < boost_time_s_) {
                thrust = boost_thrust_n_;
                mdot = -(prop_mass * 0.65) / std::max(0.1, boost_time_s_);
            } else if (ft < total_burn) {
                thrust = sustain_thrust_n_;
                mdot = -(prop_mass * 0.35) / std::max(0.1, sustain_time_s_);
            }
            const Vec3 v_air = st.vel - env.wind_enu_mps;
            const double spd = v_air.norm();
            const Vec3 fwd = st.vel.norm() > 1e-3 ? Vec3(st.vel.normalized()) : Vec3::UnitX();
            const Vec3 drag = (spd > 1e-3) ? Vec3(-drag_k_ * spd * v_air) : Vec3::Zero();
            const double mass = std::max(mass_burnout_kg_, st.mass);
            Vec3 acc = (fwd * thrust + drag) / mass + a_cmd + Vec3(0.0, 0.0, -kGravity);
            // Soft cap at max aerodynamic speed
            if (st.vel.norm() >= max_speed_mps_ && acc.dot(fwd) > 0.0) {
                acc -= fwd * acc.dot(fwd);
            }
            return {acc, mdot};
        };

        // Classic 4th-order Runge-Kutta integration
        const MissileState y0{self.transform.pos, self.transform.vel, mass_kg_};
        auto [a1, dm1] = eval_accel(y0, flight_time_s_);
        const MissileState y1{y0.pos + 0.5 * dt * y0.vel, y0.vel + 0.5 * dt * a1,
                              std::max(mass_burnout_kg_, y0.mass + 0.5 * dt * dm1)};
        auto [a2, dm2] = eval_accel(y1, flight_time_s_ + 0.5 * dt);
        const MissileState y2{y0.pos + 0.5 * dt * y1.vel, y0.vel + 0.5 * dt * a2,
                              std::max(mass_burnout_kg_, y0.mass + 0.5 * dt * dm2)};
        auto [a3, dm3] = eval_accel(y2, flight_time_s_ + 0.5 * dt);
        const MissileState y3{y0.pos + dt * y2.vel, y0.vel + dt * a3,
                              std::max(mass_burnout_kg_, y0.mass + dt * dm3)};
        auto [a4, dm4] = eval_accel(y3, flight_time_s_ + dt);

        self.transform.pos = y0.pos + (dt / 6.0) * (y0.vel + 2.0 * y1.vel + 2.0 * y2.vel + y3.vel);
        self.transform.vel = y0.vel + (dt / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
        self.transform.acc = (a1 + 2.0 * a2 + 2.0 * a3 + a4) / 6.0;
        mass_kg_ = std::max(mass_burnout_kg_, y0.mass + (dt / 6.0) * (dm1 + 2.0 * dm2 + 2.0 * dm3 + dm4));
        flight_time_s_ += dt;

        if (self.transform.vel.norm() > 1e-3) {
            self.transform.orientation = CoordinateFrame::quat_from_forward_enu(self.transform.vel);
        }

        // Terrain / building collision check
        if (flight_time_s_ > 0.2) {
            const Vec3 delta = self.transform.pos - m_pos0;
            const double seg_len = delta.norm();
            if (seg_len > 1e-3) {
                const RayHit hit = world.raycast(m_pos0, delta / seg_len, seg_len);
                if (hit.hit) {
                    detonated_ = true;
                    self.alive = false;
                    self.transform.pos = hit.point;
                    hit_state_ = "IMPACT_TERRAIN";
                    const LlaCoord lla = world.coord_frame().enu_to_lla(hit.point);
                    events.emit(SimEvent{
                        t_us, "DETONATION", self.id, target_id_,
                        self.name + " 撞击" + (hit.medium == RayMedium::BUILDING ? "建筑" : "地形"),
                        {{"lon_deg", lla.lon_deg}, {"lat_deg", lla.lat_deg}, {"alt_m", lla.alt_m},
                         {"miss_distance_m", -1.0}}
                    });
                    return;
                }
            }
        }

        // Continuous segment CPA proximity fuze check against target segment (t_pos0 -> t_pos0 + t_vel * dt)
        if (tgt && tgt->alive && flight_time_s_ > 0.25) {
            const Vec3 t_pos1 = t_pos0 + t_vel * dt;
            const CpaResult cpa = compute_segment_cpa(m_pos0, self.transform.pos, t_pos0, t_pos1);
            const double r_now = (self.transform.pos - t_pos1).norm();
            const double v_close = -(t_vel - self.transform.vel).dot(
                (t_pos1 - self.transform.pos).norm() > 1e-4
                    ? (t_pos1 - self.transform.pos).normalized()
                    : Vec3::UnitX());

            const bool inside_fuze = cpa.miss_distance_m <= fuze_radius_m_;
            const bool just_passed_min = (prev_dist_m_ < 60.0 && cpa.miss_distance_m > prev_dist_m_ + 0.05 && v_close < 0.0);
            prev_dist_m_ = std::min(prev_dist_m_, r_now);

            if (inside_fuze || (just_passed_min && prev_dist_m_ <= lethal_radius_m_ * 2.5)) {
                detonated_ = true;
                self.alive = false;
                self.transform.pos = cpa.point_a;
                last_miss_m_ = cpa.miss_distance_m;
                hit_state_ = inside_fuze ? "DETONATED_PROX" : "MISSED_PASS";

                const LlaCoord lla = world.coord_frame().enu_to_lla(cpa.point_a);
                events.emit(SimEvent{
                    t_us + static_cast<SimTimeUs>(cpa.s * static_cast<double>(dt_us)),
                    "DETONATION", self.id, target_id_,
                    self.name + (inside_fuze ? " 近炸引信起爆" : " 脱靶过点起爆") +
                        " (脱靶量 " + std::to_string(cpa.miss_distance_m).substr(0, 4) + " m)",
                    {{"lon_deg", lla.lon_deg}, {"lat_deg", lla.lat_deg}, {"alt_m", lla.alt_m},
                     {"miss_distance_m", cpa.miss_distance_m},
                     {"cpa_enu", {cpa.point_a.x(), cpa.point_a.y(), cpa.point_a.z()}}}
                });

                if (cpa.miss_distance_m <= lethal_radius_m_ * 2.0) {
                    InteractionPacket pkt;
                    pkt.timestamp_us = t_us + static_cast<SimTimeUs>(cpa.s * static_cast<double>(dt_us));
                    pkt.effector_entity_id = launcher_id_;
                    pkt.effector_id = effector_id_;
                    pkt.target_entity_id = target_id_;
                    pkt.effect_type = EffectType::KINETIC_IMPACT;
                    pkt.miss_distance_m = cpa.miss_distance_m;
                    pkt.payload = {
                        {"kind", "proximity_fragments"},
                        {"fragment_count", fragment_count_},
                        {"fragment_speed_mps", fragment_speed_mps_},
                        {"lethal_radius_m", lethal_radius_m_},
                        {"miss_distance_m", cpa.miss_distance_m}
                    };
                    interactions.push(std::move(pkt));
                }
                return;
            }
        }

        if (flight_time_s_ >= max_flight_time_s_) {
            detonated_ = true;
            self.alive = false;
            hit_state_ = "SELF_DESTRUCT";
            events.emit(SimEvent{
                t_us, "INFO", self.id, target_id_,
                self.name + " 达到最大飞行时间自毁",
                {}
            });
        }
    }

private:
    EntityId launcher_id_{0};
    std::string effector_id_;
    EntityId target_id_{0};
    Vec3 last_target_pos_{Vec3::Zero()};

    double boost_thrust_n_{420.0};
    double boost_time_s_{1.2};
    double sustain_thrust_n_{85.0};
    double sustain_time_s_{3.5};
    double mass_initial_kg_{2.8};
    double mass_burnout_kg_{1.7};
    double mass_kg_{2.8};
    double drag_k_{0.00075};
    double max_speed_mps_{420.0};
    double max_lateral_g_{24.0};
    double pn_gain_{4.0};
    double seeker_fov_half_deg_{45.0};
    double fuze_radius_m_{4.5};
    double lethal_radius_m_{6.0};
    int fragment_count_{180};
    double fragment_speed_mps_{1100.0};
    double max_flight_time_s_{15.0};
    double seeker_noise_mrad_{0.35};

    double flight_time_s_{0.0};
    double prev_dist_m_{1e9};
    double last_miss_m_{-1.0};
    bool detonated_{false};
    std::string hit_state_{"BOOST"};
};

}  // namespace

std::unique_ptr<Entity> spawn_micro_missile_entity(
    EntityId launcher_id,
    const std::string& effector_id,
    const Vec3& launch_pos_enu,
    const Vec3& launch_vel_enu,
    EntityId target_entity_id,
    const Vec3& initial_target_pos,
    const nlohmann::json& params) {
    auto ent = std::make_unique<Entity>();
    ent->name = params.value("missile_name", "微型拦截导弹");
    ent->model_id = params.value("model_id", "missile_cuas_micro");
    ent->role = "missile";
    ent->faction = "blue";
    ent->glb_asset = params.value("glb_asset", "micro_missile.glb");
    ent->mesh_axis_fix.scale = params.value("mesh_scale", 1.8);
    ent->mesh_axis_fix.min_pixel_size = params.value("min_pixel_size", 44.0);
    ent->transform.pos = launch_pos_enu;
    ent->transform.vel = launch_vel_enu;
    ent->transform.orientation = CoordinateFrame::quat_from_forward_enu(launch_vel_enu);
    ent->prev_transform = ent->transform;
    ent->state_tag = "BOOST";
    ent->mover = std::make_unique<MissileMover>(launcher_id, effector_id, target_entity_id,
                                                initial_target_pos, params);
    return ent;
}

void register_missile_movers(PluginRegistry& registry) {
    registry.register_mover("micro_missile", [](const nlohmann::json& p) {
        Vec3 tgt_pos = Vec3::Zero();
        if (p.contains("target_pos_enu") && p["target_pos_enu"].is_array() && p["target_pos_enu"].size() >= 3) {
            tgt_pos = Vec3(p["target_pos_enu"][0].get<double>(),
                           p["target_pos_enu"][1].get<double>(),
                           p["target_pos_enu"][2].get<double>());
        }
        return std::make_unique<MissileMover>(
            p.value("launcher_id", EntityId{0}),
            p.value("effector_id", std::string("missile")),
            p.value("target_entity_id", EntityId{0}),
            tgt_pos, p);
    });
}

}  // namespace cuas
