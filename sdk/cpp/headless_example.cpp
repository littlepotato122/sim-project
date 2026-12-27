#include "cuas/cuas_plugin.hpp"
#include "sim_core/sim_facade.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    const std::string data_dir = argc > 1 ? argv[1] : "data";

    sim_core::PluginRegistry registry;
    cuas::register_cuas_plugin(registry);

    // Load default catalog into map
    nlohmann::json catalog_map = nlohmann::json::object();
    {
        std::ifstream in(data_dir + "/catalog/default_catalog.json");
        nlohmann::json arr;
        in >> arr;
        for (const auto& item : arr) catalog_map[item["id"].get<std::string>()] = item;
    }

    // Load Mountain Convoy scenario & map
    nlohmann::json sc_doc, map_meta;
    {
        std::ifstream in(data_dir + "/scenarios/mountain_convoy_missile.json");
        in >> sc_doc;
    }
    {
        std::ifstream in(data_dir + "/maps/mountain_valley.json");
        in >> map_meta;
    }

    auto world = std::make_shared<sim_core::SpatialWorld>(
        sim_core::SpatialWorld::load_from_json(map_meta, data_dir + "/maps"));

    sim_core::SimFacade facade(registry, cuas::assemble_cuas_scenario);

    // 1. Single headless run
    auto single = facade.run_single(world, sc_doc["config"], catalog_map, 42, false);
    std::cout << "[Single Run] seed=42 detected=" << single.metrics.detected
              << " damage=" << sim_core::to_string(single.metrics.max_damage_level)
              << " miss_m=" << single.metrics.miss_distance_m
              << " kill_time_s=" << single.metrics.kill_time_s
              << " component=" << single.metrics.killed_component << "\n";

    // 2. Multi-threaded Monte Carlo (50 trials, no frontend)
    sim_core::MonteCarloConfig mc;
    mc.num_trials = 50;
    mc.num_threads = 4;
    mc.master_seed = 2026;
    mc.perturbations.azimuth_spread_deg = 25.0;
    mc.perturbations.wind_speed_max_mps = 6.0;

    auto summary = facade.run_monte_carlo(world, sc_doc["config"], catalog_map, mc);
    std::cout << "[Monte Carlo] trials=" << summary.total_trials
              << " elapsed_ms=" << summary.elapsed_ms
              << " Pd=" << summary.pd
              << " Pk_mission=" << summary.pk_mission
              << " Pk_hard=" << summary.pk_hard
              << " mean_miss_m=" << summary.mean_miss_distance_m << "\n";
    return 0;
}
