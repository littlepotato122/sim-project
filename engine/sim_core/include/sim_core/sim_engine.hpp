#pragma once

#include "sim_core/decision.hpp"
#include "sim_core/entity.hpp"
#include "sim_core/event_bus.hpp"
#include "sim_core/external_adapter.hpp"
#include "sim_core/registry.hpp"
#include "sim_core/rng.hpp"
#include "sim_core/spatial_world.hpp"
#include "sim_core/telemetry.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace sim_core {

struct TrialMetrics {
    int trial_index{0};
    uint64_t trial_seed{0};
    double attack_azimuth_deg{0.0};
    double uav_start_alt_agl_m{0.0};
    double wind_speed_mps{0.0};

    bool detected{false};
    bool tracked{false};
    bool engaged{false};
    double detect_time_s{-1.0};
    double detect_range_m{-1.0};
    double track_lock_time_s{-1.0};
    double first_engage_time_s{-1.0};
    double kill_time_s{-1.0};
    double sim_duration_s{0.0};
    double miss_distance_m{-1.0};
    double closest_approach_m{-1.0};
    double min_dist_to_asset_m{-1.0};

    int missiles_fired{0};
    int bda_ceasefire_count{0};
    int eo_mountain_bg_samples{0};
    int eo_sky_bg_samples{0};
    int eo_track_breaks{0};

    DamageLevel max_damage_level{DamageLevel::L0_NONE};
    std::string killed_component;
    std::string primary_effector;
    std::string finish_reason;
    nlohmann::json extra = nlohmann::json::object();

    nlohmann::json to_json() const;
};

struct PerturbationConfig {
    double azimuth_spread_deg{0.0};
    double altitude_spread_m{0.0};
    double wind_speed_max_mps{0.0};
    double speed_spread_mps{0.0};
    double visibility_min_km{0.0};
};

struct MonteCarloConfig {
    int num_trials{100};
    int num_threads{4};
    uint64_t master_seed{42};
    PerturbationConfig perturbations;
};

struct MonteCarloSummary {
    int total_trials{0};
    uint64_t master_seed{42};
    double elapsed_ms{0.0};
    double pd{0.0};
    double p_track{0.0};
    double p_engage{0.0};
    double pk_mission{0.0};   // >= L2_MISSION_KILL
    double pk_hard{0.0};      // == L3_CATASTROPHIC_KILL
    double mean_detect_range_m{0.0};
    double mean_detect_time_s{0.0};
    double mean_engage_time_s{0.0};
    double mean_kill_time_s{0.0};
    double mean_miss_distance_m{0.0};
    double mean_missiles_fired{0.0};
    nlohmann::json component_kills = nlohmann::json::object();
    nlohmann::json damage_distribution = nlohmann::json::object();
    nlohmann::json azimuth_bins = nlohmann::json::array();
    std::vector<TrialMetrics> trials;

    nlohmann::json to_json(bool include_trials = false) const;
};

struct SubstepHookResult {
    bool triggered_cpa{false};
    double miss_distance_m{-1.0};
};

using SubstepFn = std::function<void(Entity& actor, SimTimeUs t_us, SimTimeUs dt_us,
                                     const ISpatialWorld& world, const EnvironmentState& env,
                                     const EntityManager& snapshot, DeterministicRng& rng,
                                     EventBus& events, InteractionBus& interactions)>;

// Scenario assembly helper callback (provided by business plugin or custom plugin)
using ScenarioAssemblerFn = std::function<void(
    const nlohmann::json& scenario_config,
    const nlohmann::json& catalog_map,
    const PluginRegistry& registry,
    const ISpatialWorld& world,
    EnvironmentState& env,
    EntityManager& entities,
    Vec3& protected_center_enu,
    double& max_duration_s,
    std::string& epoch_utc)>;

class SimEngine {
public:
    SimEngine(const PluginRegistry& registry, std::shared_ptr<const ISpatialWorld> world);

    void set_assembler(ScenarioAssemblerFn fn) { assembler_ = std::move(fn); }
    void set_external_adapter(IExternalAdapter* adapter) { adapter_ = adapter; }
    void set_detail_level(DetailLevel lvl) { detail_level_ = lvl; }
    void set_time_scale(double scale) { time_scale_ = scale > 0.0 ? scale : 1.0; }
    void set_record_czml(bool enable) { record_czml_ = enable; }

    void load_scenario(const nlohmann::json& scenario_config,
                       const nlohmann::json& catalog_map,
                       uint64_t seed);

    // Executes exactly ONE deterministic base step (kBaseStepUs = 10 ms) through the 6-phase barrier.
    TelemetryFrame step_once();

    // Runs simulation to completion (HEADLESS or recording CZML).
    TrialMetrics run_to_completion(int trial_index = 0);

    bool is_finished() const { return finished_; }
    SimTimeUs sim_time_us() const { return sim_time_us_; }
    const std::string& finish_reason() const { return finish_reason_; }
    const EntityManager& entities() const { return entities_; }
    const std::vector<TrackState>& tracks() const { return track_pool_; }
    const EnvironmentState& env() const { return env_; }
    const std::vector<CzmlSampleRecord>& czml_samples() const { return czml_samples_; }
    const std::string& epoch_utc() const { return epoch_utc_; }
    const std::string& scenario_name() const { return scenario_name_; }
    uint64_t seed() const { return seed_; }

    TrialMetrics collect_metrics(int trial_index = 0) const;
    nlohmann::json export_czml() const;

private:
    TelemetryFrame build_telemetry_frame(const std::vector<SimEvent>& step_events,
                                         const std::vector<VisualPrimitive>& visuals);
    void check_termination();

    const PluginRegistry& registry_;
    std::shared_ptr<const ISpatialWorld> world_;
    ScenarioAssemblerFn assembler_;
    IExternalAdapter* adapter_{nullptr};

    EnvironmentState env_;
    EntityManager entities_;
    EventBus event_bus_;
    InteractionBus interaction_bus_;
    std::vector<TrackState> track_pool_;
    DeterministicRng rng_{42};
    uint64_t seed_{42};

    std::string scenario_name_{"scenario"};
    std::string epoch_utc_{"2026-01-01T00:00:00Z"};
    Vec3 protected_center_enu_{Vec3::Zero()};
    SimTimeUs max_duration_us_{45'000'000};
    SimTimeUs sim_time_us_{0};
    uint64_t tick_count_{0};

    DetailLevel detail_level_{DetailLevel::FULL};
    double time_scale_{1.0};
    bool finished_{false};
    std::string finish_reason_;
    bool record_czml_{false};
    std::vector<CzmlSampleRecord> czml_samples_;

    // Tracked KPI metrics
    bool detected_{false};
    bool tracked_{false};
    bool engaged_{false};
    double detect_time_s_{-1.0};
    double detect_range_m_{-1.0};
    double track_lock_time_s_{-1.0};
    double first_engage_time_s_{-1.0};
    double kill_time_s_{-1.0};
    double best_miss_m_{-1.0};
    double closest_approach_m_{1e9};
    double min_dist_to_asset_m_{1e9};
    int missiles_fired_{0};
    int bda_ceasefire_count_{0};
    int eo_mountain_bg_samples_{0};
    int eo_sky_bg_samples_{0};
    int eo_track_breaks_{0};
    std::string primary_effector_;
    double attack_azimuth_deg_{0.0};
    double uav_start_alt_agl_m_{0.0};
    double wind_speed_mps_{0.0};
};

nlohmann::json apply_scenario_perturbations(const nlohmann::json& base_cfg,
                                            const nlohmann::json& catalog_map,
                                            const PerturbationConfig& pert,
                                            DeterministicRng& prng,
                                            double& out_az_deg,
                                            double& out_alt_agl,
                                            double& out_wind);

class MonteCarloRunner {
public:
    static MonteCarloSummary run(
        const PluginRegistry& registry,
        ScenarioAssemblerFn assembler,
        std::shared_ptr<const ISpatialWorld> world,
        const nlohmann::json& scenario_config,
        const nlohmann::json& catalog_map,
        const MonteCarloConfig& mc_config,
        std::function<void(int completed, int total)> progress_cb = nullptr,
        std::atomic<bool>* cancel_flag = nullptr);
};

}  // namespace sim_core
