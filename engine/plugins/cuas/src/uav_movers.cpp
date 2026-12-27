#include "cuas/cuas_plugin.hpp"

#include "sim_core/coordinates.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace cuas {

using namespace sim_core;

namespace {

class UavMultirotorMover : public IMover {
public:
    explicit UavMultirotorMover(const nlohmann::json& p) {
        max_speed_mps_ = p.value("speed_mps", p.value("max_speed_mps", 16.0));
        max_accel_mps2_ = p.value("max_accel_mps2", 6.0);
        waypoints_agl_ = p.value("waypoints_agl", true);
        if (p.contains("waypoints_enu") && p["waypoints_enu"].is_array()) {
            for (const auto& wp : p["waypoints_enu"]) {
                if (wp.is_array() && wp.size() >= 3) {
                    waypoints_.emplace_back(wp[0].get<double>(), wp[1].get<double>(), wp[2].get<double>());
                }
            }
        }
    }

    std::string type_name() const override { return "uav_multirotor"; }
    std::string state_tag() const override { return fc_state_; }

    void on_damage_state_changed(DamageLevel level, const std::string& reason) override {
        if (level == DamageLevel::L3_CATASTROPHIC_KILL) {
            if (fc_state_ != "CRASHED") {
                fc_state_ = "FALLING_CRASH";
            }
        } else if (level == DamageLevel::L2_MISSION_KILL && fc_state_ == "MISSION") {
            if (reason.find("rth") != std::string::npos) fc_state_ = "RTH";
            else if (reason.find("land") != std::string::npos) fc_state_ = "FORCED_LANDING";
            else fc_state_ = "HOVER_LOST_LINK";
        }
    }

    void on_soft_kill_command(const std::string& mode) override {
        if (fc_state_ == "FALLING_CRASH" || fc_state_ == "CRASHED") return;
        if (mode == "RTH") fc_state_ = "RTH";
        else if (mode == "FORCED_LANDING") fc_state_ = "FORCED_LANDING";
        else fc_state_ = "HOVER_LOST_LINK";
    }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState& env,
              const EntityManager&, DeterministicRng&,
              EventBus& events, InteractionBus&) override {
        const double dt = us_to_sec(dt_us);
        if (!initialized_) {
            initialized_ = true;
            if (!waypoints_.empty()) {
                Vec3 p0 = waypoints_[0];
                if (waypoints_agl_) p0.z() = world.height_at(p0.x(), p0.y()) + p0.z();
                self.transform.pos = p0;
                home_pos_ = p0;
            } else {
                home_pos_ = self.transform.pos;
            }
        }

        const double ground_z = world.height_at(self.transform.pos.x(), self.transform.pos.y());

        if (fc_state_ == "FALLING_CRASH") {
            // Ballistic falling crash with aerodynamic drag and wind drift
            const Vec3 rel_v = self.transform.vel - env.wind_enu_mps;
            const Vec3 drag_acc = -0.25 * rel_v.norm() * rel_v;
            const Vec3 acc(drag_acc.x(), drag_acc.y(), -kGravity + drag_acc.z());
            self.transform.vel += acc * dt;
            self.transform.pos += self.transform.vel * dt;
            self.transform.acc = acc;

            // Tumble attitude during crash
            const double tumble = us_to_sec(t_us) * 240.0;
            self.transform.orientation = CoordinateFrame::hpr_deg_to_quat(
                HprDeg{std::fmod(tumble, 360.0), -45.0, std::fmod(tumble * 1.4, 360.0)});

            const double g_new = world.height_at(self.transform.pos.x(), self.transform.pos.y());
            if (self.transform.pos.z() <= g_new + 0.2) {
                self.transform.pos.z() = g_new + 0.2;
                self.transform.vel = Vec3::Zero();
                self.transform.acc = Vec3::Zero();
                self.alive = false;
                fc_state_ = "CRASHED";
                events.emit(SimEvent{
                    t_us, "IMPACT_GROUND", self.id, 0,
                    self.name + " 失控坠毁触地",
                    {{"enu", {self.transform.pos.x(), self.transform.pos.y(), self.transform.pos.z()}}}
                });
            }
            return;
        }

        if (fc_state_ == "HOVER_LOST_LINK") {
            hover_timer_s_ += dt;
            // Smoothly brake to hover
            const Vec3 desired_vel = Vec3::Zero();
            Vec3 dv = desired_vel - self.transform.vel;
            const double max_dv = max_accel_mps2_ * dt;
            if (dv.norm() > max_dv) dv = dv.normalized() * max_dv;
            self.transform.vel += dv;
            self.transform.pos += self.transform.vel * dt;
            if (hover_timer_s_ > 6.0) {
                fc_state_ = "HOVER_TIMEOUT";
                self.alive = false;
            }
            return;
        }

        if (fc_state_ == "FORCED_LANDING") {
            self.transform.vel = Vec3(0.0, 0.0, -3.5);
            self.transform.pos += self.transform.vel * dt;
            if (self.transform.pos.z() <= ground_z + 0.3) {
                self.transform.pos.z() = ground_z + 0.3;
                self.transform.vel = Vec3::Zero();
                fc_state_ = "LANDED";
                self.alive = false;
            }
            return;
        }

        if (fc_state_ == "RTH") {
            Vec3 to_home = home_pos_ - self.transform.pos;
            const double d = to_home.norm();
            if (d < 8.0) {
                self.transform.vel = Vec3::Zero();
                fc_state_ = "RTH_COMPLETE";
                self.alive = false;
                return;
            }
            const Vec3 desired_vel = (to_home / d) * (max_speed_mps_ * 0.85);
            Vec3 dv = desired_vel - self.transform.vel;
            const double max_dv = max_accel_mps2_ * dt;
            if (dv.norm() > max_dv) dv = dv.normalized() * max_dv;
            self.transform.vel += dv;
            self.transform.pos += self.transform.vel * dt;
            if (self.transform.pos.z() < ground_z + 5.0) self.transform.pos.z() = ground_z + 5.0;
            self.transform.orientation = CoordinateFrame::quat_from_forward_enu(self.transform.vel);
            return;
        }

        if (fc_state_ != "MISSION" || waypoints_.empty()) return;

        Vec3 target_wp = waypoints_[wp_idx_];
        if (waypoints_agl_) {
            target_wp.z() = world.height_at(target_wp.x(), target_wp.y()) + target_wp.z();
        }
        Vec3 to_wp = target_wp - self.transform.pos;
        const double dist = to_wp.norm();
        if (dist < 6.0 && wp_idx_ + 1 < waypoints_.size()) {
            wp_idx_++;
            target_wp = waypoints_[wp_idx_];
            if (waypoints_agl_) target_wp.z() = world.height_at(target_wp.x(), target_wp.y()) + target_wp.z();
            to_wp = target_wp - self.transform.pos;
        }

        const Vec3 dir = to_wp.norm() > 1e-6 ? to_wp.normalized() : Vec3::UnitX();
        const Vec3 desired_vel = dir * max_speed_mps_;
        Vec3 dv = desired_vel - self.transform.vel;
        const double max_dv = max_accel_mps2_ * dt;
        if (dv.norm() > max_dv) dv = dv.normalized() * max_dv;

        self.transform.acc = dt > 1e-6 ? Vec3(dv / dt) : Vec3::Zero();
        self.transform.vel += dv;
        self.transform.pos += self.transform.vel * dt;

        // Terrain safety floor while alive in MISSION
        const double min_z = world.height_at(self.transform.pos.x(), self.transform.pos.y()) + 3.0;
        if (self.transform.pos.z() < min_z) self.transform.pos.z() = min_z;

        // Slight nose-down pitch during forward quadrotor cruise
        HprDeg hpr = CoordinateFrame::quat_to_hpr_deg(CoordinateFrame::quat_from_forward_enu(self.transform.vel));
        const double spd_ratio = std::clamp(self.transform.vel.norm() / std::max(1.0, max_speed_mps_), 0.0, 1.0);
        hpr.pitch_deg = std::clamp(hpr.pitch_deg - 6.0 * spd_ratio, -25.0, 25.0);
        self.transform.orientation = CoordinateFrame::hpr_deg_to_quat(hpr);
    }

private:
    std::vector<Vec3> waypoints_;
    size_t wp_idx_{1};
    bool waypoints_agl_{true};
    double max_speed_mps_{16.0};
    double max_accel_mps2_{6.0};
    Vec3 home_pos_{Vec3::Zero()};
    std::string fc_state_{"MISSION"};
    double hover_timer_s_{0.0};
    bool initialized_{false};
};

}  // namespace

void register_uav_movers(PluginRegistry& registry) {
    registry.register_mover("uav_multirotor", [](const nlohmann::json& p) {
        return std::make_unique<UavMultirotorMover>(p);
    });
}

}  // namespace cuas
