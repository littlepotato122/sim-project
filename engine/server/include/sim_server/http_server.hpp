#pragma once

#include "sim_server/asset_manager.hpp"
#include "sim_server/sim_session_manager.hpp"
#include "sim_storage/repository.hpp"

#include <string>

namespace sim_server {

struct ServerConfig {
    std::string host{"0.0.0.0"};
    int http_port{8080};
    int ws_port{8081};
    std::string data_dir{"data"};
    std::string model_lib_dir;  // Optional external .glb repository (CUAS_MODEL_LIB_DIR)
    std::string db_path{"data/cuas_sim.db"};
    std::string web_dist_dir{"web/dist"};
};

void run_server(const ServerConfig& cfg);

}  // namespace sim_server
