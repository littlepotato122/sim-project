#include "sim_storage/sqlite_repository.hpp"

#include <sqlite3.h>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace sim_storage {

namespace {

std::string now_iso_utc() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm utc_tm{};
#ifdef _WIN32
    gmtime_s(&utc_tm, &tt);
#else
    gmtime_r(&tt, &utc_tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &utc_tm);
    return std::string(buf);
}

std::string col_text(sqlite3_stmt* stmt, int col) {
    const unsigned char* p = sqlite3_column_text(stmt, col);
    return p ? std::string(reinterpret_cast<const char*>(p)) : std::string();
}

nlohmann::json parse_json_safe(const std::string& s) {
    if (s.empty()) return nlohmann::json::object();
    try {
        return nlohmann::json::parse(s);
    } catch (...) {
        return nlohmann::json::object();
    }
}

void bind_text(sqlite3_stmt* stmt, int idx, const std::string& val) {
    sqlite3_bind_text(stmt, idx, val.c_str(), static_cast<int>(val.size()), SQLITE_TRANSIENT);
}

}  // namespace

nlohmann::json CatalogItem::to_json() const {
    return {
        {"id", id},
        {"category", category},
        {"model_type", model_type},
        {"name", name},
        {"is_builtin", is_builtin},
        {"glb_asset", glb_asset},
        {"mesh_axis_fix", mesh_axis_fix},
        {"params", params},
        {"updated_at", updated_at}
    };
}

CatalogItem CatalogItem::from_json(const nlohmann::json& j) {
    CatalogItem c;
    c.id = j.value("id", "");
    c.category = j.value("category", "weapon");
    c.model_type = j.value("model_type", "");
    c.name = j.value("name", c.id);
    c.is_builtin = j.value("is_builtin", false);
    c.glb_asset = j.value("glb_asset", "");
    c.mesh_axis_fix = j.value("mesh_axis_fix", nlohmann::json::object());
    c.params = j.value("params", nlohmann::json::object());
    c.updated_at = j.value("updated_at", now_iso_utc());
    return c;
}

nlohmann::json ScenarioRecord::to_json() const {
    return {
        {"id", id},
        {"name", name},
        {"scene_type", scene_type},
        {"is_template", is_template},
        {"description", description},
        {"config", config},
        {"created_at", created_at},
        {"updated_at", updated_at}
    };
}

ScenarioRecord ScenarioRecord::from_json(const nlohmann::json& j) {
    ScenarioRecord s;
    s.id = j.value("id", "");
    s.name = j.value("name", s.id);
    s.scene_type = j.value("scene_type", "mountain");
    s.is_template = j.value("is_template", false);
    s.description = j.value("description", "");
    s.config = j.value("config", nlohmann::json::object());
    s.created_at = j.value("created_at", now_iso_utc());
    s.updated_at = j.value("updated_at", now_iso_utc());
    return s;
}

nlohmann::json SimulationRunRecord::to_json() const {
    return {
        {"id", id},
        {"scenario_id", scenario_id},
        {"run_mode", run_mode},
        {"total_trials", total_trials},
        {"completed_trials", completed_trials},
        {"master_seed", master_seed},
        {"status", status},
        {"scenario_snapshot", scenario_snapshot},
        {"summary_metrics", summary_metrics},
        {"started_at", started_at},
        {"finished_at", finished_at}
    };
}

nlohmann::json TrialDbRecord::to_json() const {
    return {
        {"run_id", run_id},
        {"trial_index", trial_index},
        {"trial_seed", trial_seed},
        {"detected", detected},
        {"tracked", tracked},
        {"engaged", engaged},
        {"detect_range_m", detect_range_m},
        {"detect_time_s", detect_time_s},
        {"engage_time_s", engage_time_s},
        {"kill_time_s", kill_time_s},
        {"miss_distance_m", miss_distance_m},
        {"attack_azimuth_deg", attack_azimuth_deg},
        {"wind_speed_mps", wind_speed_mps},
        {"missiles_fired", missiles_fired},
        {"damage_level", damage_level},
        {"killed_component", killed_component},
        {"finish_reason", finish_reason},
        {"replay_file_path", replay_file_path}
    };
}

SqliteRepository::SqliteRepository(const std::string& db_path) {
    namespace fs = std::filesystem;
    if (db_path != ":memory:") {
        const fs::path p(db_path);
        if (p.has_parent_path()) fs::create_directories(p.parent_path());
    }
    if (sqlite3_open(db_path.c_str(), &db_) != SQLITE_OK) {
        std::string err = db_ ? sqlite3_errmsg(db_) : "unknown";
        if (db_) sqlite3_close(db_);
        throw std::runtime_error("Failed to open SQLite DB: " + err);
    }
    try {
        exec_sql("PRAGMA journal_mode=WAL;");
        exec_sql("PRAGMA synchronous=NORMAL;");
        exec_sql("PRAGMA busy_timeout=5000;");
        exec_sql("PRAGMA foreign_keys=ON;");
        init_schema();
    } catch (...) {
        sqlite3_close(db_);
        db_ = nullptr;
        throw;
    }
}

SqliteRepository::~SqliteRepository() {
    std::lock_guard<std::mutex> lock(mtx_);
    if (db_) {
        sqlite3_close(db_);
        db_ = nullptr;
    }
}

void SqliteRepository::exec_sql(const char* sql) {
    char* errmsg = nullptr;
    if (sqlite3_exec(db_, sql, nullptr, nullptr, &errmsg) != SQLITE_OK) {
        std::string err = errmsg ? errmsg : "SQL error";
        sqlite3_free(errmsg);
        throw std::runtime_error("SQLite exec error: " + err);
    }
}

bool SqliteRepository::exec_sql_nothrow(const char* sql) {
    char* errmsg = nullptr;
    if (sqlite3_exec(db_, sql, nullptr, nullptr, &errmsg) != SQLITE_OK) {
        sqlite3_free(errmsg);
        return false;
    }
    return true;
}

void SqliteRepository::init_schema() {
    exec_sql(R"SQL(
        CREATE TABLE IF NOT EXISTS catalog_items (
            id TEXT PRIMARY KEY,
            category TEXT NOT NULL,
            model_type TEXT NOT NULL,
            name TEXT NOT NULL,
            is_builtin INTEGER NOT NULL DEFAULT 0,
            glb_asset TEXT NOT NULL DEFAULT '',
            mesh_axis_fix_json TEXT NOT NULL DEFAULT '{}',
            params_json TEXT NOT NULL DEFAULT '{}',
            updated_at TEXT NOT NULL
        );

        CREATE TABLE IF NOT EXISTS scenarios (
            id TEXT PRIMARY KEY,
            name TEXT NOT NULL,
            scene_type TEXT NOT NULL,
            is_template INTEGER NOT NULL DEFAULT 0,
            description TEXT NOT NULL DEFAULT '',
            config_json TEXT NOT NULL DEFAULT '{}',
            created_at TEXT NOT NULL,
            updated_at TEXT NOT NULL
        );

        CREATE TABLE IF NOT EXISTS simulation_runs (
            id TEXT PRIMARY KEY,
            scenario_id TEXT NOT NULL,
            run_mode TEXT NOT NULL,
            total_trials INTEGER NOT NULL,
            completed_trials INTEGER NOT NULL DEFAULT 0,
            master_seed INTEGER NOT NULL,
            status TEXT NOT NULL,
            scenario_snapshot_json TEXT NOT NULL DEFAULT '{}',
            summary_metrics_json TEXT NOT NULL DEFAULT '{}',
            started_at TEXT NOT NULL,
            finished_at TEXT NOT NULL DEFAULT ''
        );

        CREATE TABLE IF NOT EXISTS trial_records (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            run_id TEXT NOT NULL,
            trial_index INTEGER NOT NULL,
            trial_seed INTEGER NOT NULL,
            detected INTEGER NOT NULL,
            tracked INTEGER NOT NULL,
            engaged INTEGER NOT NULL,
            detect_range_m REAL NOT NULL,
            detect_time_s REAL NOT NULL,
            engage_time_s REAL NOT NULL,
            kill_time_s REAL NOT NULL,
            miss_distance_m REAL NOT NULL,
            attack_azimuth_deg REAL NOT NULL,
            wind_speed_mps REAL NOT NULL,
            missiles_fired INTEGER NOT NULL,
            damage_level TEXT NOT NULL,
            killed_component TEXT NOT NULL,
            finish_reason TEXT NOT NULL,
            replay_file_path TEXT NOT NULL DEFAULT '',
            UNIQUE(run_id, trial_index),
            FOREIGN KEY(run_id) REFERENCES simulation_runs(id) ON DELETE CASCADE
        );

        CREATE INDEX IF NOT EXISTS idx_trial_run ON trial_records(run_id, trial_index);
        CREATE UNIQUE INDEX IF NOT EXISTS idx_trial_run_unique ON trial_records(run_id, trial_index);
    )SQL");
}

void SqliteRepository::seed_from_directories(const std::string& catalog_json_path,
                                             const std::string& scenarios_dir) {
    namespace fs = std::filesystem;
    if (fs::exists(catalog_json_path)) {
        std::ifstream in(catalog_json_path);
        if (in) {
            nlohmann::json arr;
            in >> arr;
            if (arr.is_array()) {
                for (const auto& j : arr) {
                    CatalogItem item = CatalogItem::from_json(j);
                    if (!get_catalog_item(item.id).has_value()) {
                        upsert_catalog_item(item);
                    }
                }
            }
        }
    }
    if (fs::exists(scenarios_dir) && fs::is_directory(scenarios_dir)) {
        for (const auto& entry : fs::directory_iterator(scenarios_dir)) {
            if (entry.path().extension() != ".json") continue;
            std::ifstream in(entry.path());
            if (!in) continue;
            nlohmann::json j;
            in >> j;
            ScenarioRecord sc = ScenarioRecord::from_json(j);
            if (!sc.id.empty() && !get_scenario(sc.id).has_value()) {
                upsert_scenario(sc);
            }
        }
    }
}

std::vector<CatalogItem> SqliteRepository::list_catalog(const std::string& category) {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<CatalogItem> out;
    const char* sql = category.empty()
                          ? "SELECT id,category,model_type,name,is_builtin,glb_asset,mesh_axis_fix_json,params_json,updated_at FROM catalog_items ORDER BY category, is_builtin DESC, id;"
                          : "SELECT id,category,model_type,name,is_builtin,glb_asset,mesh_axis_fix_json,params_json,updated_at FROM catalog_items WHERE category=? ORDER BY is_builtin DESC, id;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
    if (!category.empty()) bind_text(stmt, 1, category);
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        CatalogItem c;
        c.id = col_text(stmt, 0);
        c.category = col_text(stmt, 1);
        c.model_type = col_text(stmt, 2);
        c.name = col_text(stmt, 3);
        c.is_builtin = sqlite3_column_int(stmt, 4) != 0;
        c.glb_asset = col_text(stmt, 5);
        c.mesh_axis_fix = parse_json_safe(col_text(stmt, 6));
        c.params = parse_json_safe(col_text(stmt, 7));
        c.updated_at = col_text(stmt, 8);
        out.push_back(std::move(c));
    }
    sqlite3_finalize(stmt);
    return out;
}

std::optional<CatalogItem> SqliteRepository::get_catalog_item(const std::string& id) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = "SELECT id,category,model_type,name,is_builtin,glb_asset,mesh_axis_fix_json,params_json,updated_at FROM catalog_items WHERE id=?;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return std::nullopt;
    bind_text(stmt, 1, id);
    std::optional<CatalogItem> out;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        CatalogItem c;
        c.id = col_text(stmt, 0);
        c.category = col_text(stmt, 1);
        c.model_type = col_text(stmt, 2);
        c.name = col_text(stmt, 3);
        c.is_builtin = sqlite3_column_int(stmt, 4) != 0;
        c.glb_asset = col_text(stmt, 5);
        c.mesh_axis_fix = parse_json_safe(col_text(stmt, 6));
        c.params = parse_json_safe(col_text(stmt, 7));
        c.updated_at = col_text(stmt, 8);
        out = std::move(c);
    }
    sqlite3_finalize(stmt);
    return out;
}

bool SqliteRepository::upsert_catalog_item(const CatalogItem& item) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = R"SQL(
        INSERT INTO catalog_items(id,category,model_type,name,is_builtin,glb_asset,mesh_axis_fix_json,params_json,updated_at)
        VALUES(?,?,?,?,?,?,?,?,?)
        ON CONFLICT(id) DO UPDATE SET
            category=excluded.category,
            model_type=excluded.model_type,
            name=excluded.name,
            glb_asset=excluded.glb_asset,
            mesh_axis_fix_json=excluded.mesh_axis_fix_json,
            params_json=excluded.params_json,
            updated_at=excluded.updated_at;
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    bind_text(stmt, 1, item.id);
    bind_text(stmt, 2, item.category);
    bind_text(stmt, 3, item.model_type);
    bind_text(stmt, 4, item.name);
    sqlite3_bind_int(stmt, 5, item.is_builtin ? 1 : 0);
    bind_text(stmt, 6, item.glb_asset);
    bind_text(stmt, 7, item.mesh_axis_fix.dump());
    bind_text(stmt, 8, item.params.dump());
    bind_text(stmt, 9, item.updated_at.empty() ? now_iso_utc() : item.updated_at);
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE;
    sqlite3_finalize(stmt);
    return ok;
}

bool SqliteRepository::delete_catalog_item(const std::string& id) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = "DELETE FROM catalog_items WHERE id=? AND is_builtin=0;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    bind_text(stmt, 1, id);
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE && sqlite3_changes(db_) > 0;
    sqlite3_finalize(stmt);
    return ok;
}

nlohmann::json SqliteRepository::build_catalog_map() {
    nlohmann::json map = nlohmann::json::object();
    for (const auto& item : list_catalog()) {
        map[item.id] = item.to_json();
    }
    return map;
}

std::vector<ScenarioRecord> SqliteRepository::list_scenarios() {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<ScenarioRecord> out;
    const char* sql = "SELECT id,name,scene_type,is_template,description,config_json,created_at,updated_at FROM scenarios ORDER BY is_template DESC, updated_at DESC, id;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        ScenarioRecord s;
        s.id = col_text(stmt, 0);
        s.name = col_text(stmt, 1);
        s.scene_type = col_text(stmt, 2);
        s.is_template = sqlite3_column_int(stmt, 3) != 0;
        s.description = col_text(stmt, 4);
        s.config = parse_json_safe(col_text(stmt, 5));
        s.created_at = col_text(stmt, 6);
        s.updated_at = col_text(stmt, 7);
        out.push_back(std::move(s));
    }
    sqlite3_finalize(stmt);
    return out;
}

std::optional<ScenarioRecord> SqliteRepository::get_scenario(const std::string& id) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = "SELECT id,name,scene_type,is_template,description,config_json,created_at,updated_at FROM scenarios WHERE id=?;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return std::nullopt;
    bind_text(stmt, 1, id);
    std::optional<ScenarioRecord> out;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        ScenarioRecord s;
        s.id = col_text(stmt, 0);
        s.name = col_text(stmt, 1);
        s.scene_type = col_text(stmt, 2);
        s.is_template = sqlite3_column_int(stmt, 3) != 0;
        s.description = col_text(stmt, 4);
        s.config = parse_json_safe(col_text(stmt, 5));
        s.created_at = col_text(stmt, 6);
        s.updated_at = col_text(stmt, 7);
        out = std::move(s);
    }
    sqlite3_finalize(stmt);
    return out;
}

bool SqliteRepository::upsert_scenario(const ScenarioRecord& sc) {
    std::lock_guard<std::mutex> lock(mtx_);
    const std::string ts = now_iso_utc();
    const char* sql = R"SQL(
        INSERT INTO scenarios(id,name,scene_type,is_template,description,config_json,created_at,updated_at)
        VALUES(?,?,?,?,?,?,?,?)
        ON CONFLICT(id) DO UPDATE SET
            name=excluded.name,
            scene_type=excluded.scene_type,
            description=excluded.description,
            config_json=excluded.config_json,
            updated_at=excluded.updated_at;
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    bind_text(stmt, 1, sc.id);
    bind_text(stmt, 2, sc.name);
    bind_text(stmt, 3, sc.scene_type);
    sqlite3_bind_int(stmt, 4, sc.is_template ? 1 : 0);
    bind_text(stmt, 5, sc.description);
    bind_text(stmt, 6, sc.config.dump());
    bind_text(stmt, 7, sc.created_at.empty() ? ts : sc.created_at);
    bind_text(stmt, 8, ts);
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE;
    sqlite3_finalize(stmt);
    return ok;
}

bool SqliteRepository::delete_scenario(const std::string& id) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = "DELETE FROM scenarios WHERE id=? AND is_template=0;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    bind_text(stmt, 1, id);
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE && sqlite3_changes(db_) > 0;
    sqlite3_finalize(stmt);
    return ok;
}

bool SqliteRepository::create_run(const SimulationRunRecord& run) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = R"SQL(
        INSERT INTO simulation_runs(id,scenario_id,run_mode,total_trials,completed_trials,master_seed,status,scenario_snapshot_json,summary_metrics_json,started_at,finished_at)
        VALUES(?,?,?,?,?,?,?,?,?,?,?);
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    bind_text(stmt, 1, run.id);
    bind_text(stmt, 2, run.scenario_id);
    bind_text(stmt, 3, run.run_mode);
    sqlite3_bind_int(stmt, 4, run.total_trials);
    sqlite3_bind_int(stmt, 5, run.completed_trials);
    sqlite3_bind_int64(stmt, 6, static_cast<sqlite3_int64>(run.master_seed));
    bind_text(stmt, 7, run.status);
    bind_text(stmt, 8, run.scenario_snapshot.dump());
    bind_text(stmt, 9, run.summary_metrics.dump());
    bind_text(stmt, 10, run.started_at.empty() ? now_iso_utc() : run.started_at);
    bind_text(stmt, 11, run.finished_at);
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE;
    sqlite3_finalize(stmt);
    return ok;
}

bool SqliteRepository::update_run_progress(const std::string& run_id, int completed_trials,
                                           const std::string& status,
                                           const nlohmann::json& summary_metrics) {
    std::lock_guard<std::mutex> lock(mtx_);
    const bool keep_existing_summary =
        summary_metrics.is_null() || (summary_metrics.is_object() && summary_metrics.empty());
    const std::string finished = (status == "COMPLETED" || status == "FAILED") ? now_iso_utc() : std::string();
    const char* sql = keep_existing_summary
                          ? "UPDATE simulation_runs SET completed_trials=?, status=?, finished_at=? WHERE id=?;"
                          : "UPDATE simulation_runs SET completed_trials=?, status=?, summary_metrics_json=?, finished_at=? WHERE id=?;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
    sqlite3_bind_int(stmt, 1, completed_trials);
    bind_text(stmt, 2, status);
    if (keep_existing_summary) {
        bind_text(stmt, 3, finished);
        bind_text(stmt, 4, run_id);
    } else {
        bind_text(stmt, 3, summary_metrics.dump());
        bind_text(stmt, 4, finished);
        bind_text(stmt, 5, run_id);
    }
    const bool ok = sqlite3_step(stmt) == SQLITE_DONE;
    sqlite3_finalize(stmt);
    return ok;
}

std::vector<SimulationRunRecord> SqliteRepository::list_runs(int limit) {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<SimulationRunRecord> out;
    const char* sql = "SELECT id,scenario_id,run_mode,total_trials,completed_trials,master_seed,status,scenario_snapshot_json,summary_metrics_json,started_at,finished_at FROM simulation_runs ORDER BY started_at DESC, id DESC LIMIT ?;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
    sqlite3_bind_int(stmt, 1, limit);
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        SimulationRunRecord r;
        r.id = col_text(stmt, 0);
        r.scenario_id = col_text(stmt, 1);
        r.run_mode = col_text(stmt, 2);
        r.total_trials = sqlite3_column_int(stmt, 3);
        r.completed_trials = sqlite3_column_int(stmt, 4);
        r.master_seed = static_cast<uint64_t>(sqlite3_column_int64(stmt, 5));
        r.status = col_text(stmt, 6);
        r.scenario_snapshot = parse_json_safe(col_text(stmt, 7));
        r.summary_metrics = parse_json_safe(col_text(stmt, 8));
        r.started_at = col_text(stmt, 9);
        r.finished_at = col_text(stmt, 10);
        out.push_back(std::move(r));
    }
    sqlite3_finalize(stmt);
    return out;
}

std::optional<SimulationRunRecord> SqliteRepository::get_run(const std::string& id) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = "SELECT id,scenario_id,run_mode,total_trials,completed_trials,master_seed,status,scenario_snapshot_json,summary_metrics_json,started_at,finished_at FROM simulation_runs WHERE id=?;";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return std::nullopt;
    bind_text(stmt, 1, id);
    std::optional<SimulationRunRecord> out;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        SimulationRunRecord r;
        r.id = col_text(stmt, 0);
        r.scenario_id = col_text(stmt, 1);
        r.run_mode = col_text(stmt, 2);
        r.total_trials = sqlite3_column_int(stmt, 3);
        r.completed_trials = sqlite3_column_int(stmt, 4);
        r.master_seed = static_cast<uint64_t>(sqlite3_column_int64(stmt, 5));
        r.status = col_text(stmt, 6);
        r.scenario_snapshot = parse_json_safe(col_text(stmt, 7));
        r.summary_metrics = parse_json_safe(col_text(stmt, 8));
        r.started_at = col_text(stmt, 9);
        r.finished_at = col_text(stmt, 10);
        out = std::move(r);
    }
    sqlite3_finalize(stmt);
    return out;
}

bool SqliteRepository::insert_trial_batch(const std::vector<TrialDbRecord>& records) {
    if (records.empty()) return true;
    std::lock_guard<std::mutex> lock(mtx_);
    if (!exec_sql_nothrow("BEGIN TRANSACTION;")) return false;
    const char* sql = R"SQL(
        INSERT INTO trial_records(
            run_id,trial_index,trial_seed,detected,tracked,engaged,
            detect_range_m,detect_time_s,engage_time_s,kill_time_s,miss_distance_m,
            attack_azimuth_deg,wind_speed_mps,missiles_fired,damage_level,
            killed_component,finish_reason,replay_file_path
        ) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?);
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        exec_sql_nothrow("ROLLBACK;");
        return false;
    }
    for (const auto& t : records) {
        sqlite3_reset(stmt);
        bind_text(stmt, 1, t.run_id);
        sqlite3_bind_int(stmt, 2, t.trial_index);
        sqlite3_bind_int64(stmt, 3, static_cast<sqlite3_int64>(t.trial_seed));
        sqlite3_bind_int(stmt, 4, t.detected ? 1 : 0);
        sqlite3_bind_int(stmt, 5, t.tracked ? 1 : 0);
        sqlite3_bind_int(stmt, 6, t.engaged ? 1 : 0);
        sqlite3_bind_double(stmt, 7, t.detect_range_m);
        sqlite3_bind_double(stmt, 8, t.detect_time_s);
        sqlite3_bind_double(stmt, 9, t.engage_time_s);
        sqlite3_bind_double(stmt, 10, t.kill_time_s);
        sqlite3_bind_double(stmt, 11, t.miss_distance_m);
        sqlite3_bind_double(stmt, 12, t.attack_azimuth_deg);
        sqlite3_bind_double(stmt, 13, t.wind_speed_mps);
        sqlite3_bind_int(stmt, 14, t.missiles_fired);
        bind_text(stmt, 15, t.damage_level);
        bind_text(stmt, 16, t.killed_component);
        bind_text(stmt, 17, t.finish_reason);
        bind_text(stmt, 18, t.replay_file_path);
        if (sqlite3_step(stmt) != SQLITE_DONE) {
            sqlite3_finalize(stmt);
            exec_sql_nothrow("ROLLBACK;");
            return false;
        }
    }
    sqlite3_finalize(stmt);
    if (!exec_sql_nothrow("COMMIT;")) {
        exec_sql_nothrow("ROLLBACK;");
        return false;
    }
    return true;
}

std::vector<TrialDbRecord> SqliteRepository::list_trials(const std::string& run_id, int limit, int offset) {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<TrialDbRecord> out;
    const char* sql = R"SQL(
        SELECT run_id,trial_index,trial_seed,detected,tracked,engaged,
               detect_range_m,detect_time_s,engage_time_s,kill_time_s,miss_distance_m,
               attack_azimuth_deg,wind_speed_mps,missiles_fired,damage_level,
               killed_component,finish_reason,replay_file_path
        FROM trial_records WHERE run_id=? ORDER BY trial_index ASC LIMIT ? OFFSET ?;
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
    bind_text(stmt, 1, run_id);
    sqlite3_bind_int(stmt, 2, limit);
    sqlite3_bind_int(stmt, 3, offset);
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        TrialDbRecord t;
        t.run_id = col_text(stmt, 0);
        t.trial_index = sqlite3_column_int(stmt, 1);
        t.trial_seed = static_cast<uint64_t>(sqlite3_column_int64(stmt, 2));
        t.detected = sqlite3_column_int(stmt, 3) != 0;
        t.tracked = sqlite3_column_int(stmt, 4) != 0;
        t.engaged = sqlite3_column_int(stmt, 5) != 0;
        t.detect_range_m = sqlite3_column_double(stmt, 6);
        t.detect_time_s = sqlite3_column_double(stmt, 7);
        t.engage_time_s = sqlite3_column_double(stmt, 8);
        t.kill_time_s = sqlite3_column_double(stmt, 9);
        t.miss_distance_m = sqlite3_column_double(stmt, 10);
        t.attack_azimuth_deg = sqlite3_column_double(stmt, 11);
        t.wind_speed_mps = sqlite3_column_double(stmt, 12);
        t.missiles_fired = sqlite3_column_int(stmt, 13);
        t.damage_level = col_text(stmt, 14);
        t.killed_component = col_text(stmt, 15);
        t.finish_reason = col_text(stmt, 16);
        t.replay_file_path = col_text(stmt, 17);
        out.push_back(std::move(t));
    }
    sqlite3_finalize(stmt);
    return out;
}

std::optional<TrialDbRecord> SqliteRepository::get_trial(const std::string& run_id, int trial_index) {
    std::lock_guard<std::mutex> lock(mtx_);
    const char* sql = R"SQL(
        SELECT run_id,trial_index,trial_seed,detected,tracked,engaged,
               detect_range_m,detect_time_s,engage_time_s,kill_time_s,miss_distance_m,
               attack_azimuth_deg,wind_speed_mps,missiles_fired,damage_level,
               killed_component,finish_reason,replay_file_path
        FROM trial_records WHERE run_id=? AND trial_index=?;
    )SQL";
    sqlite3_stmt* stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return std::nullopt;
    bind_text(stmt, 1, run_id);
    sqlite3_bind_int(stmt, 2, trial_index);
    std::optional<TrialDbRecord> out;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        TrialDbRecord t;
        t.run_id = col_text(stmt, 0);
        t.trial_index = sqlite3_column_int(stmt, 1);
        t.trial_seed = static_cast<uint64_t>(sqlite3_column_int64(stmt, 2));
        t.detected = sqlite3_column_int(stmt, 3) != 0;
        t.tracked = sqlite3_column_int(stmt, 4) != 0;
        t.engaged = sqlite3_column_int(stmt, 5) != 0;
        t.detect_range_m = sqlite3_column_double(stmt, 6);
        t.detect_time_s = sqlite3_column_double(stmt, 7);
        t.engage_time_s = sqlite3_column_double(stmt, 8);
        t.kill_time_s = sqlite3_column_double(stmt, 9);
        t.miss_distance_m = sqlite3_column_double(stmt, 10);
        t.attack_azimuth_deg = sqlite3_column_double(stmt, 11);
        t.wind_speed_mps = sqlite3_column_double(stmt, 12);
        t.missiles_fired = sqlite3_column_int(stmt, 13);
        t.damage_level = col_text(stmt, 14);
        t.killed_component = col_text(stmt, 15);
        t.finish_reason = col_text(stmt, 16);
        t.replay_file_path = col_text(stmt, 17);
        out = std::move(t);
    }
    sqlite3_finalize(stmt);
    return out;
}

}  // namespace sim_storage
