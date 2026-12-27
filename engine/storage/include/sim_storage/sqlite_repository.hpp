#pragma once

#include "sim_storage/repository.hpp"
#include <mutex>
#include <string>

struct sqlite3;

namespace sim_storage {

class SqliteRepository : public IRepository {
public:
    explicit SqliteRepository(const std::string& db_path);
    ~SqliteRepository() override;

    SqliteRepository(const SqliteRepository&) = delete;
    SqliteRepository& operator=(const SqliteRepository&) = delete;

    void seed_from_directories(const std::string& catalog_json_path,
                               const std::string& scenarios_dir);

    std::vector<CatalogItem> list_catalog(const std::string& category = "") override;
    std::optional<CatalogItem> get_catalog_item(const std::string& id) override;
    bool upsert_catalog_item(const CatalogItem& item) override;
    bool delete_catalog_item(const std::string& id) override;
    nlohmann::json build_catalog_map() override;

    std::vector<ScenarioRecord> list_scenarios() override;
    std::optional<ScenarioRecord> get_scenario(const std::string& id) override;
    bool upsert_scenario(const ScenarioRecord& sc) override;
    bool delete_scenario(const std::string& id) override;

    bool create_run(const SimulationRunRecord& run) override;
    bool update_run_progress(const std::string& run_id, int completed_trials,
                             const std::string& status,
                             const nlohmann::json& summary_metrics = nlohmann::json::object()) override;
    std::vector<SimulationRunRecord> list_runs(int limit = 50) override;
    std::optional<SimulationRunRecord> get_run(const std::string& id) override;

    bool insert_trial_batch(const std::vector<TrialDbRecord>& records) override;
    std::vector<TrialDbRecord> list_trials(const std::string& run_id, int limit = 200, int offset = 0) override;
    std::optional<TrialDbRecord> get_trial(const std::string& run_id, int trial_index) override;

private:
    void init_schema();
    void exec_sql(const char* sql);
    bool exec_sql_nothrow(const char* sql);

    sqlite3* db_{nullptr};
    std::mutex mtx_;
};

}  // namespace sim_storage
