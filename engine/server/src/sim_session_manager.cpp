#include "sim_server/sim_session_manager.hpp"

#include <algorithm>
#include <chrono>
#include <optional>

namespace sim_server {

LiveSession::~LiveSession() {
    std::lock_guard<std::mutex> lc(lifecycle_mtx);
    stop_requested.store(true);
    running.store(false);
    if (worker.joinable() && worker.get_id() != std::this_thread::get_id()) worker.join();
}

SimSessionManager::SimSessionManager(const sim_core::PluginRegistry& registry,
                                     sim_core::ScenarioAssemblerFn assembler,
                                     AssetManager& assets)
    : registry_(registry), assembler_(std::move(assembler)), assets_(assets) {}

SimSessionManager::~SimSessionManager() {
    std::lock_guard<std::mutex> lock(mtx_);
    for (auto& [id, sess] : sessions_) {
        stop_pacer(sess);
    }
    sessions_.clear();
}

std::shared_ptr<const sim_core::ISpatialWorld> SimSessionManager::build_world_for_scenario(
    const nlohmann::json& scenario_config) const {
    const std::string map_id = scenario_config.value("map_id", "mountain_valley");
    auto meta = assets_.load_map_metadata(map_id);
    if (meta.has_value()) {
        return std::make_shared<sim_core::SpatialWorld>(
            sim_core::SpatialWorld::load_from_json(*meta, assets_.maps_dir()));
    }
    return std::make_shared<sim_core::SpatialWorld>(
        sim_core::SpatialWorld::make_flat(sim_core::LlaCoord{30.658, 104.065, 0.0}, 50.0));
}

nlohmann::json SimSessionManager::create_session(const std::string& scenario_id,
                                                 const nlohmann::json& scenario_config,
                                                 const nlohmann::json& catalog_map,
                                                 uint64_t seed,
                                                 double time_scale,
                                                 sim_core::DetailLevel detail_level,
                                                 bool auto_start) {
    auto sess = std::make_shared<LiveSession>();
    sess->id = "sess_" + std::to_string(next_session_seq_.fetch_add(1));
    sess->scenario_id = scenario_id;
    sess->scenario_config = scenario_config;
    sess->catalog_map = catalog_map;
    sess->seed = seed;
    sess->time_scale.store(time_scale > 0.0 ? time_scale : 1.0);
    sess->detail_level.store(static_cast<int>(detail_level));
    sess->world = build_world_for_scenario(scenario_config);

    sess->engine = std::make_unique<sim_core::SimEngine>(registry_, sess->world);
    sess->engine->set_assembler(assembler_);
    sess->engine->set_detail_level(detail_level);
    sess->engine->set_time_scale(time_scale);
    sess->engine->set_record_czml(true);
    sess->engine->load_scenario(scenario_config, catalog_map, seed);

    // Build initial frame snapshot (sim_time = 0)
    {
        auto init_samples = sess->engine->czml_samples();
        sim_core::TelemetryFrame f;
        f.scenario_epoch_utc = sess->engine->epoch_utc();
        f.sim_time_us = 0;
        f.time_scale = time_scale;
        f.detail_level = detail_level;
        if (!init_samples.empty()) f.entities = init_samples.front().entities;
        sess->last_frame_json = f.to_json().dump();
    }

    {
        std::lock_guard<std::mutex> lock(mtx_);
        // Limit retained sessions to 8 to bound memory cleanly
        while (sessions_.size() >= 8) {
            auto it = sessions_.begin();
            stop_pacer(it->second);
            sessions_.erase(it);
        }
        sessions_[sess->id] = sess;
    }

    if (auto_start) start_pacer(sess);

    return {
        {"session_id", sess->id},
        {"scenario_id", sess->scenario_id},
        {"seed", sess->seed},
        {"time_scale", sess->time_scale.load()},
        {"detail_level", sim_core::to_string(detail_level)},
        {"running", auto_start},
        {"ws_path", "/ws/sim/" + sess->id},
        {"initial_frame", nlohmann::json::parse(sess->last_frame_json)}
    };
}

void SimSessionManager::start_pacer(const std::shared_ptr<LiveSession>& sess) {
    std::lock_guard<std::mutex> lc(sess->lifecycle_mtx);
    if (sess->running.load()) return;
    sess->stop_requested.store(false);
    if (sess->worker.joinable() && sess->worker.get_id() != std::this_thread::get_id()) {
        sess->worker.join();
    }
    sess->running.store(true);

    sess->worker = std::thread([this, sess]() {
        using clock = std::chrono::steady_clock;
        constexpr auto kWallTick = std::chrono::milliseconds(20);  // 50 Hz pacer loop
        double carry_steps = 0.0;
        auto next_wake = clock::now() + kWallTick;

        while (!sess->stop_requested.load() && sess->running.load()) {
            const double scale = std::clamp(sess->time_scale.load(), 0.25, 100.0);
            const auto dl = static_cast<sim_core::DetailLevel>(sess->detail_level.load());

            // 20 ms wall time at 1x = 2 fixed 10 ms physics steps.
            // Scaling time_scale ONLY alters how many identical 10 ms physics steps execute per wall tick!
            carry_steps += 2.0 * scale;
            int steps_to_run = static_cast<int>(carry_steps);
            carry_steps -= steps_to_run;
            if (steps_to_run > 200) steps_to_run = 200;

            std::string emit_payload;
            bool finished_now = false;
            {
                std::lock_guard<std::mutex> lock(sess->engine_mtx);
                sess->engine->set_detail_level(dl);
                sess->engine->set_time_scale(scale);

                sim_core::TelemetryFrame last_non_empty;
                std::vector<sim_core::VisualPrimitive> last_non_empty_visuals;
                std::vector<sim_core::SimEvent> merged_events;
                for (int i = 0; i < steps_to_run; ++i) {
                    if (sess->engine->is_finished()) {
                        finished_now = true;
                        break;
                    }
                    sim_core::TelemetryFrame f = sess->engine->step_once();
                    if (!f.events.empty()) {
                        merged_events.insert(merged_events.end(), f.events.begin(), f.events.end());
                    }
                    if (dl == sim_core::DetailLevel::FULL && !f.visuals.empty()) {
                        last_non_empty_visuals = f.visuals;
                    }
                    if (!f.entities.empty()) {
                        last_non_empty = std::move(f);
                    }
                    if (sess->engine->is_finished()) {
                        finished_now = true;
                        break;
                    }
                }
                if (!last_non_empty.entities.empty()) {
                    last_non_empty.events = std::move(merged_events);
                    if (dl == sim_core::DetailLevel::FULL && last_non_empty.visuals.empty() &&
                        !last_non_empty_visuals.empty()) {
                        last_non_empty.visuals = std::move(last_non_empty_visuals);
                    }
                    emit_payload = last_non_empty.to_json().dump();
                    sess->last_frame_json = emit_payload;
                }
                if (finished_now) {
                    sess->running.store(false);
                }
            }

            if (!emit_payload.empty() && broadcast_) {
                broadcast_(sess->id, emit_payload);
            }
            if (finished_now) break;

            std::this_thread::sleep_until(next_wake);
            next_wake += kWallTick;
            const auto now = clock::now();
            if (next_wake < now) next_wake = now + kWallTick;
        }
    });
}

void SimSessionManager::stop_pacer(const std::shared_ptr<LiveSession>& sess) {
    std::lock_guard<std::mutex> lc(sess->lifecycle_mtx);
    sess->running.store(false);
    sess->stop_requested.store(true);
    if (sess->worker.joinable() && sess->worker.get_id() != std::this_thread::get_id()) {
        sess->worker.join();
    }
}

nlohmann::json SimSessionManager::control_session(const std::string& session_id,
                                                  const std::string& command,
                                                  double time_scale,
                                                  const std::string& detail_str,
                                                  std::string& err) {
    std::shared_ptr<LiveSession> sess;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        auto it = sessions_.find(session_id);
        if (it == sessions_.end()) {
            err = "Session not found";
            return nlohmann::json::object();
        }
        sess = it->second;
    }

    if (command == "set_speed") {
        sess->time_scale.store(std::clamp(time_scale, 0.25, 100.0));
    } else if (command == "set_detail") {
        sess->detail_level.store(static_cast<int>(sim_core::parse_detail_level(detail_str)));
    } else if (command == "start" || command == "resume") {
        start_pacer(sess);
    } else if (command == "pause") {
        stop_pacer(sess);
    } else if (command == "reset") {
        stop_pacer(sess);
        std::lock_guard<std::mutex> lock(sess->engine_mtx);
        sess->engine->load_scenario(sess->scenario_config, sess->catalog_map, sess->seed);
        auto init_samples = sess->engine->czml_samples();
        sim_core::TelemetryFrame f;
        f.scenario_epoch_utc = sess->engine->epoch_utc();
        f.sim_time_us = 0;
        f.time_scale = sess->time_scale.load();
        f.detail_level = static_cast<sim_core::DetailLevel>(sess->detail_level.load());
        if (!init_samples.empty()) f.entities = init_samples.front().entities;
        sess->last_frame_json = f.to_json().dump();
        if (broadcast_) broadcast_(sess->id, sess->last_frame_json);
    } else if (command == "step") {
        stop_pacer(sess);
        std::string payload;
        {
            std::lock_guard<std::mutex> lock(sess->engine_mtx);
            sess->engine->set_detail_level(static_cast<sim_core::DetailLevel>(sess->detail_level.load()));
            sim_core::TelemetryFrame f;
            for (int i = 0; i < 4; ++i) {
                if (sess->engine->is_finished()) break;
                sim_core::TelemetryFrame sf = sess->engine->step_once();
                if (!sf.entities.empty()) f = std::move(sf);
            }
            if (!f.entities.empty()) {
                payload = f.to_json().dump();
                sess->last_frame_json = payload;
            }
        }
        if (!payload.empty() && broadcast_) broadcast_(sess->id, payload);
    } else {
        err = "Unknown command: " + command;
        return nlohmann::json::object();
    }

    std::lock_guard<std::mutex> lock(sess->engine_mtx);
    return {
        {"session_id", sess->id},
        {"running", sess->running.load()},
        {"time_scale", sess->time_scale.load()},
        {"detail_level", sim_core::to_string(static_cast<sim_core::DetailLevel>(sess->detail_level.load()))},
        {"sim_time_s", sim_core::us_to_sec(sess->engine->sim_time_us())},
        {"finished", sess->engine->is_finished()},
        {"finish_reason", sess->engine->finish_reason()}
    };
}

std::optional<std::string> SimSessionManager::get_latest_frame_json(const std::string& session_id) {
    std::shared_ptr<LiveSession> sess;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        auto it = sessions_.find(session_id);
        if (it == sessions_.end()) return std::nullopt;
        sess = it->second;
    }
    std::lock_guard<std::mutex> lock(sess->engine_mtx);
    return sess->last_frame_json;
}

std::optional<nlohmann::json> SimSessionManager::get_session_czml(const std::string& session_id) {
    std::shared_ptr<LiveSession> sess;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        auto it = sessions_.find(session_id);
        if (it == sessions_.end()) return std::nullopt;
        sess = it->second;
    }
    std::lock_guard<std::mutex> lock(sess->engine_mtx);
    return sess->engine->export_czml();
}

}  // namespace sim_server
