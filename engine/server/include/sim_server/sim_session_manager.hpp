#pragma once

#include "sim_core/registry.hpp"
#include "sim_core/sim_engine.hpp"
#include "sim_server/asset_manager.hpp"

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace sim_server {

using WsBroadcastFn = std::function<void(const std::string& session_id, const std::string& json_payload)>;

struct LiveSession {
    std::string id;
    std::string scenario_id;
    nlohmann::json scenario_config;
    nlohmann::json catalog_map;
    uint64_t seed{42};
    std::shared_ptr<const sim_core::ISpatialWorld> world;
    std::unique_ptr<sim_core::SimEngine> engine;

    std::atomic<bool> running{false};
    std::atomic<bool> stop_requested{false};
    std::atomic<double> time_scale{1.0};
    std::atomic<int> detail_level{static_cast<int>(sim_core::DetailLevel::FULL)};

    std::mutex lifecycle_mtx;
    std::mutex engine_mtx;
    std::thread worker;
    std::string last_frame_json;

    ~LiveSession();
};

class SimSessionManager {
public:
    SimSessionManager(const sim_core::PluginRegistry& registry,
                      sim_core::ScenarioAssemblerFn assembler,
                      AssetManager& assets);
    ~SimSessionManager();

    void set_broadcast_callback(WsBroadcastFn fn) { broadcast_ = std::move(fn); }

    std::shared_ptr<const sim_core::ISpatialWorld> build_world_for_scenario(const nlohmann::json& scenario_config) const;

    nlohmann::json create_session(const std::string& scenario_id,
                                  const nlohmann::json& scenario_config,
                                  const nlohmann::json& catalog_map,
                                  uint64_t seed,
                                  double time_scale,
                                  sim_core::DetailLevel detail_level,
                                  bool auto_start);

    nlohmann::json control_session(const std::string& session_id,
                                   const std::string& command,
                                   double time_scale,
                                   const std::string& detail_str,
                                   std::string& err);

    std::optional<std::string> get_latest_frame_json(const std::string& session_id);
    std::optional<nlohmann::json> get_session_czml(const std::string& session_id);

private:
    void start_pacer(const std::shared_ptr<LiveSession>& sess);
    void stop_pacer(const std::shared_ptr<LiveSession>& sess);

    const sim_core::PluginRegistry& registry_;
    sim_core::ScenarioAssemblerFn assembler_;
    AssetManager& assets_;
    WsBroadcastFn broadcast_;

    std::mutex mtx_;
    std::map<std::string, std::shared_ptr<LiveSession>> sessions_;
    std::atomic<uint64_t> next_session_seq_{1};
};

}  // namespace sim_server
