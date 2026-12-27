#include "cuas/cuas_plugin.hpp"

#include "sim_core/coordinates.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace cuas {

using namespace sim_core;

namespace {

class StaticPlatformMover : public IMover {
public:
    explicit StaticPlatformMover(const nlohmann::json& p) {
        if (p.contains("pos_enu") && p["pos_enu"].is_array() && p["pos_enu"].size() >= 2) {
            x_ = p["pos_enu"][0].get<double>();
            y_ = p["pos_enu"][1].get<double>();
            if (p["pos_enu"].size() >= 3) z_offset_ = p["pos_enu"][2].get<double>();
        }
        mount_height_m_ = p.value("mount_height_m", z_offset_);
        heading_deg_ = p.value("heading_deg", 0.0);
    }

    std::string type_name() const override { return "static_platform"; }
    std::string state_tag() const override { return "STATIONARY"; }

    void step(Entity& self, SimTimeUs, SimTimeUs,
              const ISpatialWorld& world, const EnvironmentState&,
              const EntityManager&, DeterministicRng&,
              EventBus&, InteractionBus&) override {
        if (!initialized_) {
            if (self.transform.pos.norm() > 1e-6 && std::abs(x_) < 1e-9 && std::abs(y_) < 1e-9) {
                x_ = self.transform.pos.x();
                y_ = self.transform.pos.y();
            }
            initialized_ = true;
        }
        const double ground = world.height_at(x_, y_);
        self.transform.pos = Vec3(x_, y_, ground + mount_height_m_);
        self.transform.vel = Vec3::Zero();
        self.transform.acc = Vec3::Zero();
        self.transform.orientation = CoordinateFrame::hpr_deg_to_quat(HprDeg{heading_deg_, 0.0, 0.0});
    }

private:
    double x_{0.0};
    double y_{0.0};
    double z_offset_{0.0};
    double mount_height_m_{2.0};
    double heading_deg_{0.0};
    bool initialized_{false};
};

class GroundRouteMover : public IMover {
public:
    explicit GroundRouteMover(const nlohmann::json& p) {
        speed_mps_ = p.value("speed_mps", 12.0);
        mount_height_m_ = p.value("mount_height_m", 2.8);
        loop_ = p.value("loop", true);
        if (p.contains("waypoints_enu") && p["waypoints_enu"].is_array()) {
            for (const auto& wp : p["waypoints_enu"]) {
                if (wp.is_array() && wp.size() >= 2) {
                    waypoints_.emplace_back(wp[0].get<double>(), wp[1].get<double>());
                }
            }
        }
    }

    std::string type_name() const override { return "ground_route"; }
    std::string state_tag() const override { return "CONVOY_MOVING"; }

    void step(Entity& self, SimTimeUs, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState&,
              const EntityManager&, DeterministicRng&,
              EventBus&, InteractionBus&) override {
        if (waypoints_.empty()) {
            self.transform.pos.z() = world.height_at(self.transform.pos.x(), self.transform.pos.y()) + mount_height_m_;
            return;
        }
        if (waypoints_.size() == 1) {
            const auto& p = waypoints_[0];
            self.transform.pos = Vec3(p.x(), p.y(), world.height_at(p.x(), p.y()) + mount_height_m_);
            self.transform.vel = Vec3::Zero();
            return;
        }

        const double dt = us_to_sec(dt_us);
        double dist_rem = speed_mps_ * dt;
        Vec3 pos_prev = self.transform.pos;

        if (!initialized_) {
            initialized_ = true;
            const auto& p0 = waypoints_[0];
            self.transform.pos = Vec3(p0.x(), p0.y(), world.height_at(p0.x(), p0.y()) + mount_height_m_);
            pos_prev = self.transform.pos;
        }

        Eigen::Vector2d cur(self.transform.pos.x(), self.transform.pos.y());
        Eigen::Vector2d dir(0.0, 1.0);

        while (dist_rem > 0.0 && seg_idx_ + 1 < waypoints_.size()) {
            const Eigen::Vector2d target = waypoints_[seg_idx_ + 1];
            const Eigen::Vector2d delta = target - cur;
            const double d = delta.norm();
            if (d < 1e-6) {
                seg_idx_++;
                if (seg_idx_ + 1 >= waypoints_.size() && loop_) {
                    std::reverse(waypoints_.begin(), waypoints_.end());
                    seg_idx_ = 0;
                }
                continue;
            }
            dir = delta / d;
            if (dist_rem < d) {
                cur += dir * dist_rem;
                dist_rem = 0.0;
            } else {
                cur = target;
                dist_rem -= d;
                seg_idx_++;
                if (seg_idx_ + 1 >= waypoints_.size() && loop_) {
                    std::reverse(waypoints_.begin(), waypoints_.end());
                    seg_idx_ = 0;
                }
            }
        }

        const double g_here = world.height_at(cur.x(), cur.y());
        const Vec3 next_pos(cur.x(), cur.y(), g_here + mount_height_m_);
        self.transform.pos = next_pos;

        if (dt > 1e-6) {
            self.transform.vel = (next_pos - pos_prev) / dt;
        }
        const double g_ahead = world.height_at(cur.x() + dir.x() * 4.0, cur.y() + dir.y() * 4.0);
        const Vec3 fwd3(dir.x() * 4.0, dir.y() * 4.0, g_ahead - g_here);
        self.transform.orientation = CoordinateFrame::quat_from_forward_enu(fwd3);
    }

private:
    std::vector<Eigen::Vector2d> waypoints_;
    size_t seg_idx_{0};
    double speed_mps_{12.0};
    double mount_height_m_{2.8};
    bool loop_{true};
    bool initialized_{false};
};

// Maritime escort placeholder ready for Phase 2 wave-spectrum scenarios
class MaritimeMover : public IMover {
public:
    explicit MaritimeMover(const nlohmann::json& p) {
        speed_mps_ = p.value("speed_mps", 8.0);
        heading_deg_ = p.value("heading_deg", 0.0);
        roll_amp_deg_ = p.value("roll_amp_deg", 3.5);
        pitch_amp_deg_ = p.value("pitch_amp_deg", 1.5);
        deck_height_m_ = p.value("deck_height_m", 6.0);
    }

    std::string type_name() const override { return "maritime_vessel"; }
    std::string state_tag() const override { return "UNDERWAY"; }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
              const ISpatialWorld& world, const EnvironmentState&,
              const EntityManager&, DeterministicRng&,
              EventBus&, InteractionBus&) override {
        const double t = us_to_sec(t_us);
        const double dt = us_to_sec(dt_us);
        const double h_rad = deg_to_rad(heading_deg_);
        const Vec3 vel(speed_mps_ * std::sin(h_rad), speed_mps_ * std::cos(h_rad), 0.0);
        self.transform.pos += vel * dt;
        self.transform.pos.z() = world.height_at(self.transform.pos.x(), self.transform.pos.y()) +
                                 deck_height_m_ + 0.35 * std::sin(0.9 * t);
        self.transform.vel = vel;
        const double roll = roll_amp_deg_ * std::sin(0.75 * t);
        const double pitch = pitch_amp_deg_ * std::sin(1.15 * t + 0.7);
        self.transform.orientation = CoordinateFrame::hpr_deg_to_quat(HprDeg{heading_deg_, pitch, roll});
    }

private:
    double speed_mps_{8.0};
    double heading_deg_{0.0};
    double roll_amp_deg_{3.5};
    double pitch_amp_deg_{1.5};
    double deck_height_m_{6.0};
};

}  // namespace

void register_platform_movers(PluginRegistry& registry) {
    registry.register_mover("static_platform", [](const nlohmann::json& p) {
        return std::make_unique<StaticPlatformMover>(p);
    });
    registry.register_mover("ground_route", [](const nlohmann::json& p) {
        return std::make_unique<GroundRouteMover>(p);
    });
    registry.register_mover("maritime_vessel", [](const nlohmann::json& p) {
        return std::make_unique<MaritimeMover>(p);
    });
}

}  // namespace cuas
