#include "cuas/cuas_plugin.hpp"

#include "sim_core/decision.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>

namespace cuas {

using namespace sim_core;

namespace {

constexpr double kBoltzmann = 1.380649e-23;
constexpr double kSpeedOfLight = 299792458.0;

double clutter_sigma0_db(LandCover lc) {
    switch (lc) {
        case LandCover::RUNWAY: return -32.0;
        case LandCover::OPEN_PLAIN: return -24.0;
        case LandCover::WATER_SEA: return -22.0;
        case LandCover::MOUNTAIN_FOREST: return -14.0;
        case LandCover::URBAN: return -10.0;
    }
    return -22.0;
}

struct EkfState {
    Eigen::Matrix<double, 6, 1> x{Eigen::Matrix<double, 6, 1>::Zero()};  // [px,py,pz,vx,vy,vz]
    Eigen::Matrix<double, 6, 6> P{Eigen::Matrix<double, 6, 6>::Identity()};
    SimTimeUs last_t_us{0};
    bool initialized{false};
    int consec_misses{0};
    int hit_window{0};
    TrackId track_id{0};
    double peak_alt_m{-1e9};
    double max_observed_h_spd{0.0};
    double hover_s{0.0};
    int obs_samples{0};
    int cruise_samples{0};
    int falling_hits{0};
    SimTimeUs last_seen_us{0};
    bool observed_falling{false};
    bool bda_confirmed{false};
};

class RadarSensor : public ISensor {
public:
    explicit RadarSensor(const nlohmann::json& p) {
        tx_power_w_ = p.value("tx_power_w", 60.0);
        freq_ghz_ = p.value("freq_ghz", 9.5);
        gain_db_ = p.value("antenna_gain_db", 26.0);
        bandwidth_hz_ = p.value("bandwidth_hz", 5.0e6);
        noise_figure_db_ = p.value("noise_figure_db", 4.5);
        system_loss_db_ = p.value("system_loss_db", 5.0);
        max_range_m_ = p.value("max_range_m", 3000.0);
        scan_interval_s_ = p.value("scan_interval_s", 0.15);
        pfa_ = p.value("pfa", 1e-6);
        doppler_notch_mps_ = p.value("doppler_notch_mps", 1.8);
        mti_improvement_db_ = p.value("mti_improvement_db", 28.0);
        range_std_m_ = p.value("range_std_m", 3.5);
        angle_std_mrad_ = p.value("angle_std_mrad", 2.0);
        m_confirm_ = p.value("m_confirm", 3);
        bda_loss_confirm_s_ = p.value("bda_loss_confirm_s", 1.4);
        beam_half_angle_deg_ = p.value("beam_half_angle_deg", 60.0);
    }

    std::string type_name() const override { return "radar_eq"; }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs,
              const ISpatialWorld& world, const EnvironmentState& env,
              const EntityManager& snapshot, DeterministicRng& rng,
              std::vector<TrackState>& track_pool,
              EventBus& events,
              std::vector<VisualPrimitive>& visuals) override {
        const SimTimeUs interval_us = sec_to_us(std::max(0.05, scan_interval_s_));
        if (last_scan_us_ >= 0 && (t_us - last_scan_us_) < interval_us) {
            return;
        }
        const double dt_s = last_scan_us_ >= 0 ? us_to_sec(t_us - last_scan_us_) : scan_interval_s_;
        last_scan_us_ = t_us;

        const double lambda = kSpeedOfLight / (freq_ghz_ * 1e9);
        const double g_lin = std::pow(10.0, gain_db_ / 10.0);
        const double loss_sys = std::pow(10.0, system_loss_db_ / 10.0);
        const double nf_lin = std::pow(10.0, noise_figure_db_ / 10.0);
        // Matched-filter effective noise bandwidth with coherent Doppler integration gain
        const double integration_gain_lin = std::pow(10.0, 22.0 / 10.0);
        const double noise_w = kBoltzmann * 290.0 * bandwidth_hz_ * nf_lin;

        // Visual sweeping radar sector cone
        double sweep_az = std::fmod(us_to_sec(t_us) * 90.0, 360.0);
        bool has_active_target = false;
        Vec3 first_tgt_pos = self.transform.pos + Vec3(500.0, 0.0, 40.0);

        for (const auto& tgt : snapshot.snapshots()) {
            if (tgt.role != "uav" || tgt.faction == self.faction) continue;
            if (!has_active_target) {
                has_active_target = true;
                first_tgt_pos = tgt.transform.pos;
                const Vec3 d = first_tgt_pos - self.transform.pos;
                sweep_az = rad_to_deg(std::atan2(d.x(), d.y()));
                if (sweep_az < 0.0) sweep_az += 360.0;
            }

            EkfState& ekf = filters_[tgt.id];
            if (ekf.track_id == 0) ekf.track_id = next_track_id_++;

            // Predict EKF forward
            if (ekf.initialized) {
                Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
                F(0, 3) = dt_s; F(1, 4) = dt_s; F(2, 5) = dt_s;
                Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
                const double q_pos = 1.5 * dt_s * dt_s;
                const double q_vel = 6.0 * dt_s;
                Q(0, 0) = Q(1, 1) = Q(2, 2) = q_pos;
                Q(3, 3) = Q(4, 4) = Q(5, 5) = q_vel;
                ekf.x = F * ekf.x;
                ekf.P = F * ekf.P * F.transpose() + Q;
            }

            const Vec3 delta = tgt.transform.pos - self.transform.pos;
            const double R = delta.norm();
            bool detected_now = false;
            double snr_db = -100.0;
            double pd = 0.0;
            BackgroundInfo bg;

            if (R > 1.0 && R <= max_range_m_ && tgt.alive) {
                const bool los = world.has_line_of_sight(self.transform.pos, tgt.transform.pos);
                if (los) {
                    const Vec3 u_los = delta / R;
                    // Atmospheric attenuation (gentle at X-band, worse in low visibility/rain)
                    const double alpha_db_km = (env.visibility_km < 3.0) ? 0.25 : 0.04;
                    const double loss_atm = std::pow(10.0, (2.0 * alpha_db_km * (R * 0.001)) / 10.0);

                    const double num = tx_power_w_ * g_lin * g_lin * lambda * lambda * tgt.rcs_m2 * integration_gain_lin;
                    const double den = std::pow(4.0 * kPi, 3.0) * std::pow(R, 4.0) * loss_sys * loss_atm;
                    const double pr = num / den;

                    // Background clutter & moving-platform relative radial velocity (smooth Gaussian Doppler notch)
                    bg = world.query_background(self.transform.pos, tgt.transform.pos, 3000.0);
                    double pc = 0.0;
                    const double v_rel_radial = (tgt.transform.vel - self.transform.vel).dot(u_los);
                    if (bg.medium != RayMedium::SKY) {
                        const double sigma0 = std::pow(10.0, clutter_sigma0_db(bg.land_cover) / 10.0) * env.clutter_scale;
                        // Pulse-compressed tactical X-band CUAS resolution cell (~1.5 deg x 5 m)
                        const double cell_area = std::max(5.0, R * deg_to_rad(1.5)) * 5.0;
                        const double pc_raw = (tx_power_w_ * g_lin * g_lin * lambda * lambda * sigma0 * cell_area * integration_gain_lin) /
                                              (std::pow(4.0 * kPi, 3.0) * std::pow(R, 4.0) * loss_sys * loss_atm);
                        // Continuous smooth Doppler notch (zero discontinuity at v_notch)
                        const double v_ratio = std::abs(v_rel_radial) / std::max(0.1, doppler_notch_mps_);
                        const double mti_eff_db = mti_improvement_db_ * (1.0 - std::exp(-v_ratio * v_ratio));
                        const double mti_lin = std::pow(10.0, mti_eff_db / 10.0);
                        pc = pc_raw / mti_lin;
                    }

                    const double sinr = pr / std::max(1e-22, noise_w + pc);
                    snr_db = 10.0 * std::log10(std::max(1e-12, sinr));
                    // Swerling-I single-scan detection probability approximation
                    pd = std::pow(pfa_, 1.0 / (1.0 + sinr));
                    detected_now = rng.bernoulli(pd);
                }
            }

            if (detected_now) {
                const double pos_noise_perp = R * (angle_std_mrad_ * 1e-3);
                // Construct noisy measurement in ENU
                const Vec3 meas_pos = tgt.transform.pos +
                                      Vec3(rng.normal(0.0, std::max(range_std_m_, pos_noise_perp * 0.5)),
                                           rng.normal(0.0, std::max(range_std_m_, pos_noise_perp * 0.5)),
                                           rng.normal(0.0, std::max(range_std_m_ * 0.8, pos_noise_perp * 0.5)));
                if (!ekf.initialized) {
                    ekf.initialized = true;
                    ekf.x.head<3>() = meas_pos;
                    // No ground-truth velocity leak: initialize at zero with wide velocity covariance
                    ekf.x.tail<3>() = Vec3::Zero();
                    ekf.P = Eigen::Matrix<double, 6, 6>::Zero();
                    ekf.P.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 25.0;
                    ekf.P.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * 225.0;
                    ekf.peak_alt_m = meas_pos.z();
                } else {
                    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
                    H(0, 0) = H(1, 1) = H(2, 2) = 1.0;
                    const double r_var = std::max(4.0, range_std_m_ * range_std_m_ + 0.25 * pos_noise_perp * pos_noise_perp);
                    const Eigen::Matrix3d Rm = Eigen::Matrix3d::Identity() * r_var;
                    const Eigen::Matrix3d S = H * ekf.P * H.transpose() + Rm;
                    const Eigen::Matrix<double, 6, 3> K = ekf.P * H.transpose() * S.inverse();
                    ekf.x = ekf.x + K * (meas_pos - H * ekf.x);
                    ekf.P = (Eigen::Matrix<double, 6, 6>::Identity() - K * H) * ekf.P;
                }
                ekf.last_t_us = t_us;
                ekf.last_seen_us = t_us;
                ekf.consec_misses = 0;
                ekf.hit_window = std::min(10, ekf.hit_window + 1);

                // Observed kinematic history (no ground-truth leak; wait for EKF convergence)
                ekf.obs_samples++;
                if (ekf.obs_samples >= 5) {
                    const double h_spd_obs = std::hypot(ekf.x(3), ekf.x(4));
                    if (ekf.obs_samples == 5) {
                        ekf.peak_alt_m = ekf.x(2);
                    } else if (ekf.x(2) > ekf.peak_alt_m) {
                        ekf.peak_alt_m = ekf.x(2);
                    }
                    if (h_spd_obs > ekf.max_observed_h_spd) ekf.max_observed_h_spd = h_spd_obs;
                    if (h_spd_obs >= 6.0) ekf.cruise_samples++;
                    // Matches damped vertical/steep falling UAV (excludes controlled downhill slope flight)
                    if (ekf.x(5) < -3.5 && std::abs(ekf.x(5)) > (0.7 * h_spd_obs + 1.0) &&
                        (ekf.peak_alt_m - ekf.x(2)) > 5.0) {
                        ekf.falling_hits++;
                    } else {
                        ekf.falling_hits = std::max(0, ekf.falling_hits - 1);
                    }
                    ekf.observed_falling = (ekf.falling_hits >= 3);
                    // Account for EKF Rayleigh horizontal velocity noise floor (~1.8 m/s) when stopped
                    if (ekf.cruise_samples >= 3 && h_spd_obs < 2.8 && std::abs(ekf.x(5)) < 2.0) {
                        ekf.hover_s += dt_s;
                    } else {
                        ekf.hover_s = std::max(0.0, ekf.hover_s - dt_s * 0.5);
                    }
                }
            } else {
                ekf.consec_misses++;
            }

            // Upsert into shared track_pool (keyed by entity + defender + sensor_type)
            TrackState* ts = nullptr;
            for (auto& existing : track_pool) {
                if (existing.associated_entity_id == tgt.id &&
                    existing.sensor_entity_id == self.id &&
                    existing.sensor_type == "radar") {
                    ts = &existing;
                    break;
                }
            }
            if (!ts && ekf.initialized) {
                TrackState nt;
                nt.track_id = ekf.track_id;
                nt.sensor_entity_id = self.id;
                nt.sensor_type = "radar";
                nt.associated_entity_id = tgt.id;
                track_pool.push_back(std::move(nt));
                ts = &track_pool.back();
            }

            if (ts) {
                const bool was_confirmed = ts->confirmed;
                const ObservedBdaState prev_bda = ts->observed_bda;
                ts->pos_enu = ekf.x.head<3>();
                ts->vel_enu = ekf.x.tail<3>();
                ts->pos_std_m = std::sqrt(std::max(1.0, ekf.P(0, 0) + ekf.P(1, 1) + ekf.P(2, 2)));
                ts->hits_in_window = ekf.hit_window;
                ts->misses_consecutive = ekf.consec_misses;
                ts->last_update_us = t_us;
                if (detected_now) {
                    ts->last_seen_us = t_us;
                    ts->snr_db = snr_db;
                    ts->detection_prob = pd;
                    ts->background_medium = bg.medium;
                    ts->background_clutter = bg.clutter_level;
                }
                if (ekf.hit_window >= m_confirm_) {
                    ts->confirmed = true;
                    ts->locked = (ekf.consec_misses <= 2);
                }
                if (!was_confirmed && ts->confirmed) {
                    events.emit(SimEvent{
                        t_us, "DETECT", self.id, tgt.id,
                        self.name + " 雷达发现并建立目标航迹 (距离 " +
                            std::to_string(static_cast<int>(R)) + " m, SNR " +
                            std::to_string(static_cast<int>(snr_db)) + " dB)",
                        {{"range_m", R}, {"snr_db", snr_db}, {"track_id", ts->track_id}}
                    });
                    events.emit(SimEvent{
                        t_us, "TRACK_LOCK", self.id, tgt.id,
                        self.name + " 雷达稳定建航跟踪",
                        {{"range_m", R}, {"snr_db", snr_db}, {"track_id", ts->track_id}}
                    });
                }

                // Sensor-observed BDA estimation (strictly latched once CONFIRMED_NEUTRALIZED)
                const double time_since_seen = us_to_sec(t_us - ts->last_seen_us);
                if (ts->confirmed && !ekf.bda_confirmed) {
                    if (ekf.observed_falling &&
                        (time_since_seen > 0.6 || (ekf.peak_alt_m - ekf.x(2)) > 12.0)) {
                        ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                        ts->bda_reason = "OBSERVED_CRASH_AND_LOSS";
                        ekf.bda_confirmed = true;
                    } else if (ekf.hover_s >= 1.2) {
                        // Sustained hover ONLY after target was previously observed cruising (>= 5 m/s)
                        ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                        ts->bda_reason = "OBSERVED_HOVER_NEUTRALIZED";
                        ekf.bda_confirmed = true;
                    } else if (time_since_seen >= bda_loss_confirm_s_ &&
                               world.has_line_of_sight(self.transform.pos, ts->pos_enu)) {
                        ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                        ts->bda_reason = "TRACK_LOST_IN_LOS";
                        ekf.bda_confirmed = true;
                    } else if (ekf.observed_falling) {
                        ts->observed_bda = ObservedBdaState::POSSIBLY_NEUTRALIZED;
                        ts->bda_reason = "OBSERVED_RAPID_DESCENT";
                    } else if (ts->observed_bda == ObservedBdaState::POSSIBLY_NEUTRALIZED) {
                        ts->observed_bda = ObservedBdaState::ALIVE;
                        ts->bda_reason.clear();
                    }
                    if (prev_bda != ts->observed_bda) {
                        events.emit(SimEvent{
                            t_us, "BDA_UPDATE", self.id, tgt.id,
                            "传感器观测毁伤判定: " + to_string(ts->observed_bda) + " (" + ts->bda_reason + ")",
                            {{"observed_bda", to_string(ts->observed_bda)}, {"reason", ts->bda_reason}}
                        });
                    }
                }
            }
        }

        // Visual radar cone primitive
        visuals.push_back(VisualPrimitive{
            "RADAR_CONE", self.id, 0,
            self.transform.pos, first_tgt_pos,
            std::min(max_range_m_, 1200.0), sweep_az, beam_half_angle_deg_ * 0.45,
            "#0ea5e9", "RADAR"
        });
    }

private:
    double tx_power_w_{60.0};
    double freq_ghz_{9.5};
    double gain_db_{26.0};
    double bandwidth_hz_{5.0e6};
    double noise_figure_db_{4.5};
    double system_loss_db_{5.0};
    double max_range_m_{3000.0};
    double scan_interval_s_{0.15};
    double pfa_{1e-6};
    double doppler_notch_mps_{1.8};
    double mti_improvement_db_{28.0};
    double range_std_m_{3.5};
    double angle_std_mrad_{2.0};
    int m_confirm_{3};
    double bda_loss_confirm_s_{1.4};
    double beam_half_angle_deg_{60.0};

    SimTimeUs last_scan_us_{-1};
    TrackId next_track_id_{100};
    std::map<EntityId, EkfState> filters_;
};

}  // namespace

void register_radar_sensors(PluginRegistry& registry) {
    registry.register_sensor("radar_eq", [](const nlohmann::json& p) {
        return std::make_unique<RadarSensor>(p);
    });
}

}  // namespace cuas
