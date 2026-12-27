#include "sim_server/http_server.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    sim_server::ServerConfig cfg;

    if (const char* env_models = std::getenv("CUAS_MODEL_LIB_DIR")) {
        if (*env_models) cfg.model_lib_dir = env_models;
    }
    if (const char* env_data = std::getenv("CUAS_DATA_DIR")) {
        if (*env_data) {
            cfg.data_dir = env_data;
            cfg.db_path = cfg.data_dir + "/cuas_sim.db";
        }
    }
    if (const char* env_db = std::getenv("CUAS_DB_PATH")) {
        if (*env_db) cfg.db_path = env_db;
    }

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) cfg.http_port = std::stoi(argv[++i]);
        else if (arg == "--ws-port" && i + 1 < argc) cfg.ws_port = std::stoi(argv[++i]);
        else if (arg == "--data-dir" && i + 1 < argc) {
            cfg.data_dir = argv[++i];
            cfg.db_path = cfg.data_dir + "/cuas_sim.db";
        } else if (arg == "--model-lib-dir" && i + 1 < argc) cfg.model_lib_dir = argv[++i];
        else if (arg == "--db" && i + 1 < argc) cfg.db_path = argv[++i];
    }

    sim_server::run_server(cfg);
    return 0;
}
