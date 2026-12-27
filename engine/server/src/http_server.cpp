#include "sim_server/http_server.hpp"

#include "cuas/cuas_plugin.hpp"
#include "sim_core/sim_facade.hpp"
#include "sim_storage/sqlite_repository.hpp"

#include <httplib.h>
#include <ixwebsocket/IXWebSocketServer.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

namespace sim_server {

namespace {

std::atomic<bool> g_shutdown{false};
void signal_handler(int) { g_shutdown.store(true); }

std::atomic<uint64_t> g_run_seq{1};

std::string make_run_id() {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    return "run_" + std::to_string(ms) + "_" + std::to_string(g_run_seq.fetch_add(1));
}

void set_cors(httplib::Response& res) {
    res.set_header("Access-Control-Allow-Origin", "*");
    res.set_header("Access-Control-Allow-Methods", "GET, POST, PUT, DELETE, OPTIONS");
    res.set_header("Access-Control-Allow-Headers", "Content-Type, X-Filename");
}

void json_resp(httplib::Response& res, int status, const nlohmann::json& body) {
    set_cors(res);
    res.status = status;
    res.set_content(body.dump(), "application/json; charset=utf-8");
}

bool parse_body(const httplib::Request& req, httplib::Response& res, nlohmann::json& out) {
    if (req.body.empty()) {
        out = nlohmann::json::object();
        return true;
    }
    try {
        out = nlohmann::json::parse(req.body);
        return true;
    } catch (const std::exception& e) {
        json_resp(res, 400, {{"error", std::string("Invalid JSON: ") + e.what()}});
        return false;
    }
}

void merge_overrides(nlohmann::json& target, const nlohmann::json& overrides) {
    if (!overrides.is_object()) return;
    for (auto it = overrides.begin(); it != overrides.end(); ++it) {
        if (it.value().is_object() && target.contains(it.key()) && target[it.key()].is_object()) {
            merge_overrides(target[it.key()], it.value());
        } else {
            target[it.key()] = it.value();
        }
    }
}

std::string content_type_for_ext(const std::string& path) {
    if (path.ends_with(".glb")) return "model/gltf-binary";
    if (path.ends_with(".png")) return "image/png";
    if (path.ends_with(".jpg") || path.ends_with(".jpeg")) return "image/jpeg";
    if (path.ends_with(".json") || path.ends_with(".czml")) return "application/json; charset=utf-8";
    if (path.ends_with(".f32") || path.ends_with(".u8")) return "application/octet-stream";
    if (path.ends_with(".js")) return "application/javascript";
    if (path.ends_with(".css")) return "text/css";
    if (path.ends_with(".html")) return "text/html; charset=utf-8";
    return "application/octet-stream";
}

bool serve_file(httplib::Response& res, const std::string& filepath) {
    std::ifstream in(filepath, std::ios::binary);
    if (!in) return false;
    std::string buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    set_cors(res);
    res.set_content(std::move(buf), content_type_for_ext(filepath));
    return true;
}

bool is_valid_category(const std::string& cat) {
    return cat == "uav" || cat == "sensor" || cat == "weapon" || cat == "platform";
}

bool parse_strict_int(const std::string& s, int& out) {
    if (s.empty()) return false;
    try {
        size_t pos = 0;
        const int v = std::stoi(s, &pos);
        if (pos != s.size()) return false;
        out = v;
        return true;
    } catch (...) {
        return false;
    }
}

std::string make_ws_base_url(const std::string& host, int ws_port) {
    const std::string h = (host.empty() || host == "0.0.0.0" || host == "::") ? "127.0.0.1" : host;
    return "ws://" + h + ":" + std::to_string(ws_port);
}

}  // namespace

void run_server(const ServerConfig& cfg) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    namespace fs = std::filesystem;
    const std::string models_dir = cfg.model_lib_dir.empty()
                                       ? (fs::path(cfg.data_dir) / "models").string()
                                       : cfg.model_lib_dir;
    const std::string maps_dir = (fs::path(cfg.data_dir) / "maps").string();
    const std::string replays_dir = (fs::path(cfg.data_dir) / "replays").string();
    const std::string catalog_seed = (fs::path(cfg.data_dir) / "catalog" / "default_catalog.json").string();
    const std::string scenarios_seed = (fs::path(cfg.data_dir) / "scenarios").string();

    sim_core::PluginRegistry registry;
    cuas::register_cuas_plugin(registry);

    AssetManager assets(models_dir, maps_dir, replays_dir);
    auto repo = std::make_shared<sim_storage::SqliteRepository>(cfg.db_path);
    repo->seed_from_directories(catalog_seed, scenarios_seed);

    SimSessionManager sessions(registry, cuas::assemble_cuas_scenario, assets);
    sim_core::SimFacade facade(registry, cuas::assemble_cuas_scenario);

    // ------------------------------------------------------------------
    // WebSocket Server (IXWebSocket)
    // ------------------------------------------------------------------
    ix::WebSocketServer ws_server(cfg.ws_port, cfg.host);
    std::mutex ws_mtx;
    std::map<std::string, std::set<ix::WebSocket*>> session_clients;
    std::map<ix::WebSocket*, std::string> client_session;

    ws_server.setOnClientMessageCallback(
        [&](std::shared_ptr<ix::ConnectionState>, ix::WebSocket& ws, const ix::WebSocketMessagePtr& msg) {
            if (msg->type == ix::WebSocketMessageType::Open) {
                std::string uri = msg->openInfo.uri;
                // Extract session id from /ws/sim/<session_id>
                std::string sid;
                const std::string prefix = "/ws/sim/";
                auto pos = uri.find(prefix);
                if (pos != std::string::npos) {
                    sid = uri.substr(pos + prefix.size());
                    auto qpos = sid.find('?');
                    if (qpos != std::string::npos) sid = sid.substr(0, qpos);
                }
                if (!sid.empty()) {
                    {
                        std::lock_guard<std::mutex> lock(ws_mtx);
                        session_clients[sid].insert(&ws);
                        client_session[&ws] = sid;
                    }
                    if (auto init = sessions.get_latest_frame_json(sid)) {
                        ws.send(*init);
                    }
                }
            } else if (msg->type == ix::WebSocketMessageType::Close) {
                std::lock_guard<std::mutex> lock(ws_mtx);
                auto it = client_session.find(&ws);
                if (it != client_session.end()) {
                    session_clients[it->second].erase(&ws);
                    client_session.erase(it);
                }
            }
        });

    sessions.set_broadcast_callback([&](const std::string& sid, const std::string& payload) {
        std::lock_guard<std::mutex> lock(ws_mtx);
        auto it = session_clients.find(sid);
        if (it == session_clients.end()) return;
        for (ix::WebSocket* client : it->second) {
            if (client) client->send(payload);
        }
    });

    auto ws_res = ws_server.listen();
    if (!ws_res.first) {
        std::cerr << "WebSocket server failed to listen on port " << cfg.ws_port << ": " << ws_res.second << "\n";
        return;
    }
    ws_server.start();

    // ------------------------------------------------------------------
    // HTTP REST Server (cpp-httplib)
    // ------------------------------------------------------------------
    httplib::Server svr;
    svr.set_payload_max_length(50 * 1024 * 1024);  // 50 MB for .glb uploads

    svr.Options(R"(.*)", [](const httplib::Request&, httplib::Response& res) {
        set_cors(res);
        res.status = 204;
    });

    svr.Get("/api/v1/health", [&](const httplib::Request&, httplib::Response& res) {
        json_resp(res, 200, {
            {"status", "ok"},
            {"engine", "sim_core C++20"},
            {"model_lib_dir", assets.model_lib_dir()},
            {"http_port", cfg.http_port},
            {"ws_port", cfg.ws_port},
            {"registered_movers", registry.mover_types()},
            {"registered_sensors", registry.sensor_types()},
            {"registered_effectors", registry.effector_types()},
            {"registered_decisions", registry.decision_maker_types()}
        });
    });

    // Catalog CRUD
    svr.Get("/api/v1/catalog", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string cat = req.has_param("category") ? req.get_param_value("category") : "";
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& item : repo->list_catalog(cat)) arr.push_back(item.to_json());
        json_resp(res, 200, arr);
    });

    svr.Get(R"(/api/v1/catalog/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        auto item = repo->get_catalog_item(req.matches[1].str());
        if (!item) return json_resp(res, 404, {{"error", "Catalog item not found"}});
        json_resp(res, 200, item->to_json());
    });

    svr.Post("/api/v1/catalog", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            if (!body.contains("id") || !body["id"].is_string() || body["id"].get<std::string>().empty()) {
                return json_resp(res, 400, {{"error", "Missing required field: id"}});
            }
            if (body.contains("category")) {
                if (!body["category"].is_string() || !is_valid_category(body["category"].get<std::string>())) {
                    return json_resp(res, 400, {{"error", "Invalid category (expected uav, sensor, weapon, or platform)"}});
                }
            }
            if (body.contains("params") && !body["params"].is_object()) {
                return json_resp(res, 400, {{"error", "Field 'params' must be a JSON object"}});
            }
            auto item = sim_storage::CatalogItem::from_json(body);
            item.is_builtin = false;
            if (!repo->upsert_catalog_item(item)) return json_resp(res, 500, {{"error", "Failed to save item"}});
            json_resp(res, 201, repo->get_catalog_item(item.id)->to_json());
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Put(R"(/api/v1/catalog/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            if (body.contains("category")) {
                if (!body["category"].is_string() || !is_valid_category(body["category"].get<std::string>())) {
                    return json_resp(res, 400, {{"error", "Invalid category (expected uav, sensor, weapon, or platform)"}});
                }
            }
            if (body.contains("params") && !body["params"].is_object()) {
                return json_resp(res, 400, {{"error", "Field 'params' must be a JSON object"}});
            }
            const std::string id = req.matches[1].str();
            auto existing = repo->get_catalog_item(id);
            body["id"] = id;
            auto item = sim_storage::CatalogItem::from_json(body);
            if (existing) item.is_builtin = existing->is_builtin;
            if (!repo->upsert_catalog_item(item)) return json_resp(res, 500, {{"error", "Failed to update item"}});
            json_resp(res, 200, repo->get_catalog_item(id)->to_json());
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Post(R"(/api/v1/catalog/([^/]+)/clone)", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            auto src = repo->get_catalog_item(req.matches[1].str());
            if (!src) return json_resp(res, 404, {{"error", "Source model not found"}});
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            auto copy = *src;
            copy.id = body.value("new_id", src->id + "_copy_" + std::to_string(g_run_seq.fetch_add(1)));
            copy.name = body.value("new_name", src->name + " (副本)");
            copy.is_builtin = false;
            copy.updated_at.clear();
            if (!repo->upsert_catalog_item(copy)) return json_resp(res, 500, {{"error", "Clone failed"}});
            json_resp(res, 201, repo->get_catalog_item(copy.id)->to_json());
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Delete(R"(/api/v1/catalog/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string id = req.matches[1].str();
        auto existing = repo->get_catalog_item(id);
        if (!existing) return json_resp(res, 404, {{"error", "Item not found"}});
        if (existing->is_builtin) return json_resp(res, 400, {{"error", "Builtin models cannot be deleted"}});
        if (!repo->delete_catalog_item(id)) return json_resp(res, 500, {{"error", "Delete failed"}});
        json_resp(res, 200, {{"deleted", id}});
    });

    // .glb Model Assets & Maps
    svr.Get("/api/v1/assets/models", [&](const httplib::Request&, httplib::Response& res) {
        json_resp(res, 200, {
            {"model_lib_dir", assets.model_lib_dir()},
            {"models", assets.list_glb_models()}
        });
    });

    svr.Post("/api/v1/assets/models", [&](const httplib::Request& req, httplib::Response& res) {
        std::string filename = req.has_header("X-Filename") ? req.get_header_value("X-Filename") : "";
        if (filename.empty() && req.has_param("filename")) filename = req.get_param_value("filename");
        const bool allow_overwrite =
            (req.has_param("overwrite") && req.get_param_value("overwrite") == "true") ||
            (req.has_header("X-Overwrite") && req.get_header_value("X-Overwrite") == "true");
        std::string payload = req.body;
        if (req.has_file("file")) {
            const auto& f = req.get_file_value("file");
            if (filename.empty()) filename = f.filename;
            payload = f.content;
        }
        std::string err, saved;
        if (!assets.save_glb_model(filename, payload, err, saved, allow_overwrite)) {
            const int status = (err.find("already exists") != std::string::npos) ? 409 : 400;
            return json_resp(res, status, {{"error", err}});
        }
        json_resp(res, 201, {
            {"filename", saved},
            {"url", "/assets/models/" + saved},
            {"size_bytes", payload.size()}
        });
    });

    svr.Get(R"(/assets/models/(.+))", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string fname = req.matches[1].str();
        auto p = assets.resolve_safe_model_path(fname);
        if (!p || !serve_file(res, *p)) json_resp(res, 404, {{"error", "Model asset not found"}});
    });

    svr.Get("/api/v1/maps", [&](const httplib::Request&, httplib::Response& res) {
        json_resp(res, 200, assets.list_maps());
    });

    svr.Get(R"(/assets/maps/(.+))", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string fname = req.matches[1].str();
        auto p = assets.resolve_safe_map_path(fname);
        if (!p || !serve_file(res, *p)) json_resp(res, 404, {{"error", "Map asset not found"}});
    });

    // Scenarios CRUD
    svr.Get("/api/v1/scenarios", [&](const httplib::Request&, httplib::Response& res) {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& s : repo->list_scenarios()) arr.push_back(s.to_json());
        json_resp(res, 200, arr);
    });

    svr.Get(R"(/api/v1/scenarios/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        auto sc = repo->get_scenario(req.matches[1].str());
        if (!sc) return json_resp(res, 404, {{"error", "Scenario not found"}});
        json_resp(res, 200, sc->to_json());
    });

    svr.Post("/api/v1/scenarios", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            if (body.contains("config") && !body["config"].is_object()) {
                return json_resp(res, 400, {{"error", "Field 'config' must be a JSON object"}});
            }
            if (!body.contains("id") || !body["id"].is_string() || body["id"].get<std::string>().empty()) {
                body["id"] = "sc_" + std::to_string(g_run_seq.fetch_add(1));
            }
            auto sc = sim_storage::ScenarioRecord::from_json(body);
            sc.is_template = false;
            if (!repo->upsert_scenario(sc)) return json_resp(res, 500, {{"error", "Failed to save scenario"}});
            json_resp(res, 201, repo->get_scenario(sc.id)->to_json());
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Put(R"(/api/v1/scenarios/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            if (body.contains("config") && !body["config"].is_object()) {
                return json_resp(res, 400, {{"error", "Field 'config' must be a JSON object"}});
            }
            const std::string id = req.matches[1].str();
            auto existing = repo->get_scenario(id);
            body["id"] = id;
            auto sc = sim_storage::ScenarioRecord::from_json(body);
            if (existing) sc.is_template = existing->is_template;
            if (!repo->upsert_scenario(sc)) return json_resp(res, 500, {{"error", "Failed to update scenario"}});
            json_resp(res, 200, repo->get_scenario(id)->to_json());
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Delete(R"(/api/v1/scenarios/([^/]+))", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string id = req.matches[1].str();
        auto existing = repo->get_scenario(id);
        if (!existing) return json_resp(res, 404, {{"error", "Scenario not found"}});
        if (existing->is_template) return json_resp(res, 400, {{"error", "Template scenarios cannot be deleted"}});
        if (!repo->delete_scenario(id)) return json_resp(res, 500, {{"error", "Delete failed"}});
        json_resp(res, 200, {{"deleted", id}});
    });

    // Helper resolving scenario config from request
    auto resolve_scenario = [&](const nlohmann::json& body, std::string& out_id, nlohmann::json& out_cfg, std::string& err) -> bool {
        if (body.contains("scenario_config") && body["scenario_config"].is_object()) {
            out_cfg = body["scenario_config"];
            out_id = body.value("scenario_id", "inline");
        } else if (body.contains("scenario_id") && body["scenario_id"].is_string()) {
            out_id = body["scenario_id"].get<std::string>();
            auto sc = repo->get_scenario(out_id);
            if (!sc) {
                err = "Scenario not found: " + out_id;
                return false;
            }
            out_cfg = sc->config;
        } else {
            err = "Must provide scenario_id or scenario_config";
            return false;
        }
        if (body.contains("overrides") && body["overrides"].is_object()) {
            merge_overrides(out_cfg, body["overrides"]);
        }
        return true;
    };

    // Headless Single Simulation API (no frontend required)
    svr.Post("/api/v1/headless/simulate", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            std::string sc_id, err;
            nlohmann::json sc_cfg;
            if (!resolve_scenario(body, sc_id, sc_cfg, err)) {
                return json_resp(res, 400, {{"error", err}});
            }
            const uint64_t seed = body.value("seed", uint64_t{42});
            const bool include_czml = body.value("include_czml", false);
            const bool save_run = body.value("save_run", false);
            auto world = sessions.build_world_for_scenario(sc_cfg);
            auto catalog_map = repo->build_catalog_map();
            auto result = facade.run_single(world, sc_cfg, catalog_map, seed, include_czml);

            nlohmann::json resp = result.metrics.to_json();
            resp["scenario_id"] = sc_id;
            if (save_run) {
                const std::string run_id = make_run_id();
                sim_storage::SimulationRunRecord run_rec;
                run_rec.id = run_id;
                run_rec.scenario_id = sc_id;
                run_rec.run_mode = "SINGLE";
                run_rec.total_trials = 1;
                run_rec.completed_trials = 1;
                run_rec.master_seed = seed;
                run_rec.status = "COMPLETED";
                run_rec.scenario_snapshot = {{"config", sc_cfg}, {"catalog_map", catalog_map}};
                run_rec.summary_metrics = result.metrics.to_json();
                run_rec.finished_at = "";
                repo->create_run(run_rec);

                sim_storage::TrialDbRecord row;
                row.run_id = run_id;
                row.trial_index = 0;
                row.trial_seed = result.metrics.trial_seed;
                row.detected = result.metrics.detected;
                row.tracked = result.metrics.tracked;
                row.engaged = result.metrics.engaged;
                row.detect_range_m = result.metrics.detect_range_m;
                row.detect_time_s = result.metrics.detect_time_s;
                row.engage_time_s = result.metrics.first_engage_time_s;
                row.kill_time_s = result.metrics.kill_time_s;
                row.miss_distance_m = result.metrics.miss_distance_m;
                row.attack_azimuth_deg = result.metrics.attack_azimuth_deg;
                row.wind_speed_mps = result.metrics.wind_speed_mps;
                row.missiles_fired = result.metrics.missiles_fired;
                row.damage_level = sim_core::to_string(result.metrics.max_damage_level);
                row.killed_component = result.metrics.killed_component;
                row.finish_reason = result.metrics.finish_reason;
                repo->insert_trial_batch({row});
                repo->update_run_progress(run_id, 1, "COMPLETED", result.metrics.to_json());
                resp["run_id"] = run_id;
            }
            if (include_czml) resp["czml"] = result.czml;
            json_resp(res, 200, resp);
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    // Headless Multi-Threaded Monte Carlo Evaluation API
    std::mutex mc_threads_mtx;
    std::vector<std::thread> mc_threads;

    svr.Post("/api/v1/headless/monte-carlo", [&](const httplib::Request& req, httplib::Response& res) {
        std::string run_id;
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            std::string sc_id, err;
            nlohmann::json sc_cfg;
            if (!resolve_scenario(body, sc_id, sc_cfg, err)) {
                return json_resp(res, 400, {{"error", err}});
            }

            sim_core::MonteCarloConfig mc;
            if (body.contains("num_trials")) {
                if (!body["num_trials"].is_number_integer()) {
                    return json_resp(res, 400, {{"error", "num_trials must be an integer"}});
                }
                const int nt = body["num_trials"].get<int>();
                if (nt < 1 || nt > 5000) {
                    return json_resp(res, 400, {{"error", "num_trials must be between 1 and 5000"}});
                }
                mc.num_trials = nt;
            } else {
                mc.num_trials = 100;
            }
            if (body.contains("num_threads")) {
                if (!body["num_threads"].is_number_integer()) {
                    return json_resp(res, 400, {{"error", "num_threads must be an integer"}});
                }
                const int th = body["num_threads"].get<int>();
                if (th < 1 || th > 16) {
                    return json_resp(res, 400, {{"error", "num_threads must be between 1 and 16"}});
                }
                mc.num_threads = th;
            } else {
                mc.num_threads = 4;
            }
            mc.master_seed = body.value("master_seed", uint64_t{42});
            if (body.contains("perturbations")) {
                if (!body["perturbations"].is_object()) {
                    return json_resp(res, 400, {{"error", "perturbations must be a JSON object"}});
                }
                const auto& pj = body["perturbations"];
                mc.perturbations.azimuth_spread_deg = pj.value("azimuth_spread_deg", 0.0);
                mc.perturbations.altitude_spread_m = pj.value("altitude_spread_m", 0.0);
                mc.perturbations.wind_speed_max_mps = pj.value("wind_speed_max_mps", 0.0);
                mc.perturbations.speed_spread_mps = pj.value("speed_spread_mps", 0.0);
                mc.perturbations.visibility_min_km = pj.value("visibility_min_km", 0.0);
                if (mc.perturbations.azimuth_spread_deg < 0.0 || mc.perturbations.altitude_spread_m < 0.0 ||
                    mc.perturbations.wind_speed_max_mps < 0.0 || mc.perturbations.speed_spread_mps < 0.0 ||
                    mc.perturbations.visibility_min_km < 0.0) {
                    return json_resp(res, 400, {{"error", "perturbation values must be non-negative"}});
                }
            }

            const bool async_mode = body.value("async", false);
            const bool include_trials = body.value("include_trials", false);
            run_id = make_run_id();
            auto catalog_map = repo->build_catalog_map();
            auto world = sessions.build_world_for_scenario(sc_cfg);

            sim_storage::SimulationRunRecord run_rec;
            run_rec.id = run_id;
            run_rec.scenario_id = sc_id;
            run_rec.run_mode = "MONTE_CARLO";
            run_rec.total_trials = mc.num_trials;
            run_rec.completed_trials = 0;
            run_rec.master_seed = mc.master_seed;
            run_rec.status = "RUNNING";
            run_rec.scenario_snapshot = {
                {"config", sc_cfg},
                {"catalog_map", catalog_map},
                {"perturbations", {
                    {"azimuth_spread_deg", mc.perturbations.azimuth_spread_deg},
                    {"altitude_spread_m", mc.perturbations.altitude_spread_m},
                    {"wind_speed_max_mps", mc.perturbations.wind_speed_max_mps},
                    {"speed_spread_mps", mc.perturbations.speed_spread_mps},
                    {"visibility_min_km", mc.perturbations.visibility_min_km}
                }}
            };
            repo->create_run(run_rec);

            auto execute_mc = [=, &registry]() -> sim_core::MonteCarloSummary {
                auto summary = sim_core::MonteCarloRunner::run(
                    registry, cuas::assemble_cuas_scenario, world, sc_cfg, catalog_map, mc,
                    [repo, run_id](int done, int) {
                        repo->update_run_progress(run_id, done, "RUNNING");
                    });

                std::vector<sim_storage::TrialDbRecord> db_rows;
                db_rows.reserve(summary.trials.size());
                for (const auto& t : summary.trials) {
                    sim_storage::TrialDbRecord row;
                    row.run_id = run_id;
                    row.trial_index = t.trial_index;
                    row.trial_seed = t.trial_seed;
                    row.detected = t.detected;
                    row.tracked = t.tracked;
                    row.engaged = t.engaged;
                    row.detect_range_m = t.detect_range_m;
                    row.detect_time_s = t.detect_time_s;
                    row.engage_time_s = t.first_engage_time_s;
                    row.kill_time_s = t.kill_time_s;
                    row.miss_distance_m = t.miss_distance_m;
                    row.attack_azimuth_deg = t.attack_azimuth_deg;
                    row.wind_speed_mps = t.wind_speed_mps;
                    row.missiles_fired = t.missiles_fired;
                    row.damage_level = sim_core::to_string(t.max_damage_level);
                    row.killed_component = t.killed_component;
                    row.finish_reason = t.finish_reason;
                    db_rows.push_back(std::move(row));
                }
                if (!repo->insert_trial_batch(db_rows)) {
                    throw std::runtime_error("Failed to insert Monte Carlo trial batch into database");
                }
                repo->update_run_progress(run_id, summary.total_trials, "COMPLETED", summary.to_json(false));
                return summary;
            };

            if (async_mode) {
                std::lock_guard<std::mutex> lock(mc_threads_mtx);
                mc_threads.emplace_back([execute_mc, repo, run_id]() {
                    try {
                        execute_mc();
                    } catch (const std::exception& e) {
                        std::cerr << "Async Monte Carlo run " << run_id << " failed: " << e.what() << "\n";
                        repo->update_run_progress(run_id, 0, "FAILED", {{"error", e.what()}});
                    } catch (...) {
                        std::cerr << "Async Monte Carlo run " << run_id << " failed with unknown exception\n";
                        repo->update_run_progress(run_id, 0, "FAILED", {{"error", "Unknown exception"}});
                    }
                });
                json_resp(res, 202, {{"run_id", run_id}, {"status", "RUNNING"}, {"total_trials", mc.num_trials}});
            } else {
                try {
                    auto summary = execute_mc();
                    nlohmann::json out = summary.to_json(include_trials);
                    out["run_id"] = run_id;
                    out["status"] = "COMPLETED";
                    json_resp(res, 200, out);
                } catch (const std::exception& e) {
                    repo->update_run_progress(run_id, 0, "FAILED", {{"error", e.what()}});
                    json_resp(res, 500, {{"error", e.what()}, {"run_id", run_id}});
                }
            }
        } catch (const std::exception& e) {
            if (!run_id.empty()) repo->update_run_progress(run_id, 0, "FAILED", {{"error", e.what()}});
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    // Runs & Trials & On-Demand Deterministic CZML Reconstruction
    svr.Get("/api/v1/runs", [&](const httplib::Request&, httplib::Response& res) {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& r : repo->list_runs(50)) {
            auto j = r.to_json();
            j.erase("scenario_snapshot");
            arr.push_back(std::move(j));
        }
        json_resp(res, 200, arr);
    });

    svr.Get(R"(/api/v1/runs/([^/]+)$)", [&](const httplib::Request& req, httplib::Response& res) {
        auto r = repo->get_run(req.matches[1].str());
        if (!r) return json_resp(res, 404, {{"error", "Run not found"}});
        auto j = r->to_json();
        j.erase("scenario_snapshot");
        json_resp(res, 200, j);
    });

    svr.Get(R"(/api/v1/runs/([^/]+)/trials$)", [&](const httplib::Request& req, httplib::Response& res) {
        int limit = 200;
        int offset = 0;
        if (req.has_param("limit")) {
            if (!parse_strict_int(req.get_param_value("limit"), limit) || limit < 1) {
                return json_resp(res, 400, {{"error", "Query parameter 'limit' must be a positive integer"}});
            }
            limit = std::clamp(limit, 1, 1000);
        }
        if (req.has_param("offset")) {
            if (!parse_strict_int(req.get_param_value("offset"), offset) || offset < 0) {
                return json_resp(res, 400, {{"error", "Query parameter 'offset' must be a non-negative integer"}});
            }
        }
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& t : repo->list_trials(req.matches[1].str(), limit, offset)) arr.push_back(t.to_json());
        json_resp(res, 200, arr);
    });

    svr.Get(R"(/api/v1/runs/([^/]+)/trials/([0-9]+)/czml$)", [&](const httplib::Request& req, httplib::Response& res) {
        const std::string run_id = req.matches[1].str();
        int idx = 0;
        if (!parse_strict_int(req.matches[2].str(), idx) || idx < 0) {
            return json_resp(res, 400, {{"error", "Invalid trial index"}});
        }
        auto run = repo->get_run(run_id);
        auto trial = repo->get_trial(run_id, idx);
        if (!run || !trial) return json_resp(res, 404, {{"error", "Run or trial not found"}});

        nlohmann::json sc_cfg = run->scenario_snapshot.value("config", nlohmann::json::object());
        nlohmann::json cat_map = run->scenario_snapshot.value("catalog_map", repo->build_catalog_map());

        // Replay exact trial perturbation deterministically from trial_seed using shared sim_core helper
        sim_core::PerturbationConfig pert;
        if (run->scenario_snapshot.contains("perturbations") && run->scenario_snapshot["perturbations"].is_object()) {
            const auto& pj = run->scenario_snapshot["perturbations"];
            pert.azimuth_spread_deg = pj.value("azimuth_spread_deg", 0.0);
            pert.altitude_spread_m = pj.value("altitude_spread_m", 0.0);
            pert.wind_speed_max_mps = pj.value("wind_speed_max_mps", 0.0);
            pert.speed_spread_mps = pj.value("speed_spread_mps", 0.0);
            pert.visibility_min_km = pj.value("visibility_min_km", 0.0);
        }
        sim_core::DeterministicRng prng(sim_core::DeterministicRng::derive_seed(trial->trial_seed, 1, 7));
        double dummy_az = 0.0, dummy_alt = 0.0, dummy_wind = 0.0;
        nlohmann::json perturbed_cfg = sim_core::apply_scenario_perturbations(
            sc_cfg, cat_map, pert, prng, dummy_az, dummy_alt, dummy_wind);

        auto world = sessions.build_world_for_scenario(perturbed_cfg);
        auto res_obj = facade.run_single(world, perturbed_cfg, cat_map, trial->trial_seed, true);
        json_resp(res, 200, res_obj.czml);
    });

    // Live Interactive WebSocket Sessions
    const std::string ws_base = make_ws_base_url(cfg.host, cfg.ws_port);

    svr.Post("/api/v1/sessions", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            std::string sc_id, err;
            nlohmann::json sc_cfg;
            if (!resolve_scenario(body, sc_id, sc_cfg, err)) {
                return json_resp(res, 400, {{"error", err}});
            }
            const double ts = body.value("time_scale", 1.0);
            if (!std::isfinite(ts) || ts <= 0.0) {
                return json_resp(res, 400, {{"error", "time_scale must be a positive finite number"}});
            }
            auto catalog_map = repo->build_catalog_map();
            auto out = sessions.create_session(
                sc_id, sc_cfg, catalog_map,
                body.value("seed", uint64_t{42}),
                ts,
                sim_core::parse_detail_level(body.value("detail_level", std::string("FULL"))),
                body.value("auto_start", false));
            out["ws_url"] = ws_base + out["ws_path"].get<std::string>();
            json_resp(res, 201, out);
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Post(R"(/api/v1/sessions/([^/]+)/control)", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            nlohmann::json body;
            if (!parse_body(req, res, body)) return;
            if (!body.is_object()) return json_resp(res, 400, {{"error", "Request body must be a JSON object"}});
            const std::string cmd = body.value("command", "");
            const double ts = body.value("time_scale", 1.0);
            if (cmd == "set_speed" && (!std::isfinite(ts) || ts <= 0.0)) {
                return json_resp(res, 400, {{"error", "time_scale must be a positive finite number"}});
            }
            std::string err;
            auto out = sessions.control_session(
                req.matches[1].str(),
                cmd,
                ts,
                body.value("detail_level", "FULL"),
                err);
            if (!err.empty()) {
                const int status = (err == "Session not found") ? 404 : 400;
                return json_resp(res, status, {{"error", err}});
            }
            json_resp(res, 200, out);
        } catch (const std::exception& e) {
            json_resp(res, 400, {{"error", std::string("Invalid request: ") + e.what()}});
        }
    });

    svr.Get(R"(/api/v1/sessions/([^/]+)/czml)", [&](const httplib::Request& req, httplib::Response& res) {
        auto czml = sessions.get_session_czml(req.matches[1].str());
        if (!czml) return json_resp(res, 404, {{"error", "Session not found"}});
        json_resp(res, 200, *czml);
    });

    // Optional built frontend static serving
    if (fs::exists(cfg.web_dist_dir)) {
        svr.set_mount_point("/", cfg.web_dist_dir);
    }

    std::cout << "CUAS Simulation Server listening: HTTP=" << cfg.host << ":" << cfg.http_port
              << " WS=" << cfg.host << ":" << cfg.ws_port
              << " ModelLib=" << assets.model_lib_dir() << "\n" << std::flush;

    std::thread http_thread([&]() {
        svr.listen(cfg.host, cfg.http_port);
    });

    while (!g_shutdown.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    svr.stop();
    ws_server.stop();
    if (http_thread.joinable()) http_thread.join();
    {
        std::lock_guard<std::mutex> lock(mc_threads_mtx);
        for (auto& t : mc_threads) {
            if (t.joinable()) t.join();
        }
    }
}

}  // namespace sim_server
