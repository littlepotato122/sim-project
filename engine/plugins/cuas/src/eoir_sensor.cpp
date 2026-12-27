#include "cuas/cuas_plugin.hpp"

#include "sim_core/decision.hpp"
#include <algorithm>
#include <cmath>
#include <map>

namespace cuas {

using namespace sim_core;

namespace {

struct EoTrackState {
    double lock_accum_s{0.0};
    bool has_prev_meas{false};
    Vec3 prev_meas_pos{Vec3::Zero()};
    Vec3 est_vel{Vec3::Zero()};
    double peak_alt_m{-1e9};
    double max_observed_h_spd{0.0};
    double hover_s{0.0};
    int cruise_samples{0};
    int falling_hits{0};
    bool observed_falling{false};
    bool bda_confirmed{false};
};

// Electro-Optical / Infrared tracker with visibility attenuation, Johnson criterion,
// per-target state, Observed BDA, and background raycast clutter degradation.
class EoIrSensor : public ISensor {
public:
    explicit EoIrSensor(const nlohmann::json& p) {
        max_range_m_ = p.value("max_range_m", 2500.0);
        focal_length_m_ = p.value("focal_length_m", 0.15);
        pixel_pitch_m_ = p.value("pixel_pitch_m", 12e-6);
        thermal_mode_ = p.value("thermal_ir", true);
        base_jitter_mrad_ = p.value("base_jitter_mrad", 0.12);
        mountain_jitter_mult_ = p.value("mountain_jitter_mult", 4.5);
        lock_scr_threshold_ = p.value("lock_scr_threshold", 2.0);
        scan_interval_s_ = p.value("scan_interval_s", 0.05);
        track_lock_confirm_s_ = p.value("track_lock_confirm_s", 0.4);
        bda_loss_confirm_s_ = p.value("bda_loss_confirm_s", 1.2);
    }

    std::string type_name() const override { return "eoir_tracker"; }

    void step(Entity& self, SimTimeUs t_us, SimTimeUs,
              const ISpatialWorld& world, const EnvironmentState& env,
              const EntityManager& snapshot, DeterministicRng& rng,
              std::vector<TrackState>& track_pool,
              EventBus& events,
              std::vector<VisualPrimitive>& visuals) override {
        const SimTimeUs interval_us = sec_to_us(std::max(0.02, scan_interval_s_));
        if (last_update_us_ >= 0 && (t_us - last_update_us_) < interval_us) return;
        const double dt = last_update_us_ >= 0 ? us_to_sec(t_us - last_update_us_) : scan_interval_s_;
        last_update_us_ = t_us;

        // Koschmieder atmospheric extinction coefficient from meteorological visibility
        const double vis_m = std::max(50.0, env.visibility_km * 1000.0);
        const double beta = 3.912 / vis_m;

        for (const auto& tgt : snapshot.snapshots()) {
            if (tgt.role != "uav" || tgt.faction == self.faction) continue;

            EoTrackState& st = eo_states_[tgt.id];
            TrackState* ts = nullptr;
            for (auto& tr : track_pool) {
                if (tr.associated_entity_id == tgt.id &&
                    tr.sensor_entity_id == self.id &&
                    tr.sensor_type == "eoir") {
                    ts = &tr;
                    break;
                }
            }

            if (!tgt.alive) {
                if (ts && ts->confirmed && !st.bda_confirmed) {
                    const double time_since_seen = us_to_sec(t_us - ts->last_seen_us);
                    if (time_since_seen >= bda_loss_confirm_s_ ||
                        (st.observed_falling && time_since_seen >= 0.4)) {
                        ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                        ts->bda_reason = "EO_TARGET_LOST_OR_CRASHED";
                        st.bda_confirmed = true;
                        events.emit(SimEvent{
                            t_us, "BDA_UPDATE", self.id, tgt.id,
                            "光电观测毁伤判定: CONFIRMED_NEUTRALIZED (" + ts->bda_reason + ")",
                            {{"observed_bda", "CONFIRMED_NEUTRALIZED"}, {"reason", ts->bda_reason}}
                        });
                    }
                }
                continue;
            }

            const Vec3 delta = tgt.transform.pos - self.transform.pos;
            const double R = delta.norm();
            if (R < 1.0 || R > max_range_m_) continue;

            const bool los = world.has_line_of_sight(self.transform.pos, tgt.transform.pos);
            if (!los) {
                st.lock_accum_s = 0.0;
                if (ts && ts->locked) {
                    ts->locked = false;
                    events.emit(SimEvent{
                        t_us, "TRACK_BREAK", self.id, tgt.id,
                        self.name + " 光电视线被地形/建筑遮蔽，跟踪失锁",
                        {{"reason", "OCCLUDED"}}
                    });
                }
                continue;
            }

            // Background raycast behind target along sensor->target extension
            const BackgroundInfo bg = world.query_background(self.transform.pos, tgt.transform.pos, 4000.0);
            const double tau = std::exp(-beta * R);
            const double day_factor = (env.is_daytime || thermal_mode_) ? 1.0 : 0.25;

            // Johnson criterion pixel span
            const double pix_span = (tgt.visual_size_m * focal_length_m_) / (R * pixel_pitch_m_);
            const double johnson_id = std::clamp((pix_span - 2.0) / 8.0, 0.0, 1.0);

            // Background clutter dramatically impacts EO/IR tracking against mountains/urban trees
            const bool complex_bg = (bg.medium != RayMedium::SKY);
            const double clutter_factor = complex_bg ? (1.0 + 3.8 * bg.clutter_level) : 1.0;
            const double effective_contrast = (thermal_mode_ ? tgt.thermal_contrast_k : 14.0) * tau * day_factor;
            const double scr = effective_contrast / std::max(0.5, 1.2 * clutter_factor);

            // Identification probability & tracking jitter driven directly by background clutter
            const double pid = std::clamp(johnson_id * (scr / (scr + 2.2)), 0.0, 0.99);
            const double jitter_mrad = base_jitter_mrad_ *
                                       (complex_bg ? (1.0 + (mountain_jitter_mult_ - 1.0) * bg.clutter_level) : 1.0) *
                                       std::max(1.0, 1.0 / std::max(0.25, tau));

            const bool can_lock = (scr >= lock_scr_threshold_) && (pix_span >= 1.5);
            const bool lock_ok = can_lock && rng.bernoulli(std::clamp(pid + 0.35, 0.0, 0.99));

            // Sample background telemetry periodically (every ~0.5 s)
            if (static_cast<int64_t>(t_us / 500'000) != static_cast<int64_t>((t_us - interval_us) / 500'000)) {
                events.emit(SimEvent{
                    t_us, "EO_BG_SAMPLE", self.id, tgt.id,
                    "",
                    {{"medium", to_string(bg.medium)}, {"clutter", bg.clutter_level},
                     {"pid", pid}, {"jitter_mrad", jitter_mrad}, {"scr", scr}}
                });
            }

            if (!ts) {
                TrackState nt;
                nt.track_id = next_track_id_++;
                nt.sensor_entity_id = self.id;
                nt.sensor_type = "eoir";
                nt.associated_entity_id = tgt.id;
                nt.last_update_us = t_us;
                nt.last_seen_us = t_us;
                track_pool.push_back(std::move(nt));
                ts = &track_pool.back();
            }

            const Vec3 meas_pos = tgt.transform.pos +
                                  Vec3(rng.normal(0.0, R * jitter_mrad * 1e-3),
                                       rng.normal(0.0, R * jitter_mrad * 1e-3),
                                       rng.normal(0.0, R * jitter_mrad * 1e-3));
            if (st.has_prev_meas && dt > 1e-4) {
                const Vec3 raw_v = (meas_pos - st.prev_meas_pos) / dt;
                st.est_vel = 0.72 * st.est_vel + 0.28 * raw_v;
            }
            st.prev_meas_pos = meas_pos;
            st.has_prev_meas = true;

            const bool was_locked = ts->locked;
            ts->pos_enu = meas_pos;
            ts->vel_enu = st.est_vel;
            ts->ang_jitter_rad = jitter_mrad * 1e-3;
            ts->pos_std_m = std::max(0.5, R * jitter_mrad * 1e-3);
            ts->identification_prob = pid;
            ts->snr_db = 10.0 * std::log10(std::max(1e-6, scr));
            ts->background_medium = bg.medium;
            ts->background_clutter = bg.clutter_level;
            ts->last_update_us = t_us;

            if (lock_ok) {
                ts->last_seen_us = t_us;
                st.lock_accum_s += dt;
                ts->misses_consecutive = 0;
                if (st.lock_accum_s >= track_lock_confirm_s_) {
                    ts->confirmed = true;
                    ts->locked = true;
                    if (!was_locked) {
                        events.emit(SimEvent{
                            t_us, "TRACK_LOCK", self.id, tgt.id,
                            self.name + " 光电稳定锁定目标 (背景: " + to_string(bg.medium) +
                                ", 抖动 " + std::to_string(jitter_mrad).substr(0, 4) + " mrad)",
                            {{"background", to_string(bg.medium)}, {"jitter_mrad", jitter_mrad},
                             {"pid", pid}, {"range_m", R}, {"track_id", ts->track_id}}
                        });
                    }
                }
            } else {
                ts->misses_consecutive++;
                if (was_locked && ts->misses_consecutive >= 4) {
                    ts->locked = false;
                    st.lock_accum_s = 0.0;
                    events.emit(SimEvent{
                        t_us, "TRACK_BREAK", self.id, tgt.id,
                        self.name + " 光电受" + (complex_bg ? "山区/建筑复杂背景杂波" : "低对比度") + "影响失锁",
                        {{"reason", complex_bg ? "CLUTTER_BG" : "LOW_SCR"}, {"scr", scr}}
                    });
                }
            }

            // Visual Observed BDA (latching once CONFIRMED_NEUTRALIZED)
            if (ts->confirmed && !st.bda_confirmed) {
                const ObservedBdaState prev_bda = ts->observed_bda;
                const double h_spd = std::hypot(st.est_vel.x(), st.est_vel.y());
                if (h_spd > st.max_observed_h_spd) st.max_observed_h_spd = h_spd;
                if (h_spd >= 6.0) st.cruise_samples++;
                if (meas_pos.z() > st.peak_alt_m) st.peak_alt_m = meas_pos.z();
                if (st.est_vel.z() < -3.5 && std::abs(st.est_vel.z()) > (0.7 * h_spd + 1.0) &&
                    (st.peak_alt_m - meas_pos.z()) > 5.0) {
                    st.falling_hits++;
                } else {
                    st.falling_hits = std::max(0, st.falling_hits - 1);
                }
                st.observed_falling = (st.falling_hits >= 3);
                if (st.cruise_samples >= 3 && h_spd < 2.8 && std::abs(st.est_vel.z()) < 2.0) {
                    st.hover_s += dt;
                } else {
                    st.hover_s = std::max(0.0, st.hover_s - dt * 0.5);
                }

                if (st.observed_falling && (st.peak_alt_m - meas_pos.z()) > 10.0) {
                    ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                    ts->bda_reason = "EO_OBSERVED_CRASH_FALL";
                    st.bda_confirmed = true;
                } else if (st.hover_s >= 1.2) {
                    ts->observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
                    ts->bda_reason = "EO_OBSERVED_HOVER_NEUTRALIZED";
                    st.bda_confirmed = true;
                } else if (st.observed_falling) {
                    ts->observed_bda = ObservedBdaState::POSSIBLY_NEUTRALIZED;
                    ts->bda_reason = "EO_OBSERVED_DESCENT";
                } else if (ts->observed_bda == ObservedBdaState::POSSIBLY_NEUTRALIZED) {
                    ts->observed_bda = ObservedBdaState::ALIVE;
                    ts->bda_reason.clear();
                }
                if (prev_bda != ts->observed_bda) {
                    events.emit(SimEvent{
                        t_us, "BDA_UPDATE", self.id, tgt.id,
                        "光电观测毁伤判定: " + to_string(ts->observed_bda) + " (" + ts->bda_reason + ")",
                        {{"observed_bda", to_string(ts->observed_bda)}, {"reason", ts->bda_reason}}
                    });
                }
            }

            // Share updated EO jitter to paired effectors (per-target map + convenience scalar)
            self.properties["eo_jitter_by_target"][std::to_string(tgt.id)] = ts->ang_jitter_rad;
            self.properties["eo_jitter_rad"] = ts->ang_jitter_rad;
            self.properties["eo_background_medium"] = to_string(bg.medium);

            visuals.push_back(VisualPrimitive{
                "EO_LOCK", self.id, tgt.id,
                self.transform.pos, tgt.transform.pos,
                R, 0.0, 4.0,
                ts->locked ? (complex_bg ? "#f59e0b" : "#10b981") : "#94a3b8",
                ts->locked ? (complex_bg ? "EO LOCK (CLUTTER)" : "EO LOCK (SKY)") : "EO SEARCH"
            });
        }
    }

private:
    double max_range_m_{2500.0};
    double focal_length_m_{0.15};
    double pixel_pitch_m_{12e-6};
    bool thermal_mode_{true};
    double base_jitter_mrad_{0.12};
    double mountain_jitter_mult_{4.5};
    double lock_scr_threshold_{2.0};
    double scan_interval_s_{0.05};
    double track_lock_confirm_s_{0.4};
    double bda_loss_confirm_s_{1.2};

    SimTimeUs last_update_us_{-1};
    std::map<EntityId, EoTrackState> eo_states_;
    TrackId next_track_id_{500};
};

}  // namespace

void register_eoir_sensors(PluginRegistry& registry) {
    registry.register_sensor("eoir_tracker", [](const nlohmann::json& p) {
        return std::make_unique<EoIrSensor>(p);
    });
}

}  // namespace cuas
