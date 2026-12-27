#pragma once

#include "sim_core/sim_engine.hpp"
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace sim_storage {

struct CatalogItem {
    std::string id;
    std::string category;     // uav, sensor, weapon, platform
    std::string model_type;   // uav_multirotor, radar_eq, eoir_tracker, micro_missile, laser_hel, rf_jammer, ...
    std::string name;
    bool is_builtin{false};
    std::string glb_asset;
    nlohmann::json mesh_axis_fix = nlohmann::json::object();
    nlohmann::json params = nlohmann::json::object();
    std::string updated_at;

    nlohmann::json to_json() const;
    static CatalogItem from_json(const nlohmann::json& j);
};

struct ScenarioRecord {
    std::string id;
    std::string name;
    std::string scene_type;
    bool is_template{false};
    std::string description;
    nlohmann::json config = nlohmann::json::object();
    std::string created_at;
    std::string updated_at;

    nlohmann::json to_json() const;
    static ScenarioRecord from_json(const nlohmann::json& j);
};

struct SimulationRunRecord {
    std::string id;
    std::string scenario_id;
    std::string run_mode;     // SINGLE, MONTE_CARLO
    int total_trials{0};
    int completed_trials{0};
    uint64_t master_seed{42};
    std::string status;       // RUNNING, COMPLETED, FAILED
    nlohmann::json scenario_snapshot = nlohmann::json::object();
    nlohmann::json summary_metrics = nlohmann::json::object();
    std::string started_at;
    std::string finished_at;

    nlohmann::json to_json() const;
};

struct TrialDbRecord {
    std::string run_id;
    int trial_index{0};
    uint64_t trial_seed{0};
    bool detected{false};
    bool tracked{false};
    bool engaged{false};
    double detect_range_m{-1.0};
    double detect_time_s{-1.0};
    double engage_time_s{-1.0};
    double kill_time_s{-1.0};
    double miss_distance_m{-1.0};
    double attack_azimuth_deg{0.0};
    double wind_speed_mps{0.0};
    int missiles_fired{0};
    std::string damage_level{"L0_NONE"};
    std::string killed_component;
    std::string finish_reason;
    std::string replay_file_path;

    nlohmann::json to_json() const;
};

// Abstract repository boundary (SQLite 3 default today, PostgreSQL / domestic DB drop-in later).
class IRepository {
public:
    virtual ~IRepository() = default;

    // Catalog CRUD
    virtual std::vector<CatalogItem> list_catalog(const std::string& category = "") = 0;
    virtual std::optional<CatalogItem> get_catalog_item(const std::string& id) = 0;
    virtual bool upsert_catalog_item(const CatalogItem& item) = 0;
    virtual bool delete_catalog_item(const std::string& id) = 0;
    virtual nlohmann::json build_catalog_map() = 0;

    // Scenario CRUD
    virtual std::vector<ScenarioRecord> list_scenarios() = 0;
    virtual std::optional<ScenarioRecord> get_scenario(const std::string& id) = 0;
    virtual bool upsert_scenario(const ScenarioRecord& sc) = 0;
    virtual bool delete_scenario(const std::string& id) = 0;

    // Simulation runs & Monte Carlo trial records
    virtual bool create_run(const SimulationRunRecord& run) = 0;
    virtual bool update_run_progress(const std::string& run_id, int completed_trials,
                                     const std::string& status,
                                     const nlohmann::json& summary_metrics = nlohmann::json::object()) = 0;
    virtual std::vector<SimulationRunRecord> list_runs(int limit = 50) = 0;
    virtual std::optional<SimulationRunRecord> get_run(const std::string& id) = 0;

    virtual bool insert_trial_batch(const std::vector<TrialDbRecord>& records) = 0;
    virtual std::vector<TrialDbRecord> list_trials(const std::string& run_id, int limit = 200, int offset = 0) = 0;
    virtual std::optional<TrialDbRecord> get_trial(const std::string& run_id, int trial_index) = 0;
};

}  // namespace sim_storage
