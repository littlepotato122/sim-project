#pragma once

#include "sim_core/sim_engine.hpp"

#include <nlohmann/json.hpp>
#include <memory>

namespace sim_core {

// Clean in-process C++ API facade for headless programmatic callers (no HTTP server or UI needed).
class SimFacade {
public:
    SimFacade(const PluginRegistry& registry, ScenarioAssemblerFn assembler);

    struct SingleRunResult {
        TrialMetrics metrics;
        nlohmann::json czml;
    };

    SingleRunResult run_single(std::shared_ptr<const ISpatialWorld> world,
                               const nlohmann::json& scenario_config,
                               const nlohmann::json& catalog_map,
                               uint64_t seed = 42,
                               bool export_czml = false) const;

    MonteCarloSummary run_monte_carlo(std::shared_ptr<const ISpatialWorld> world,
                                      const nlohmann::json& scenario_config,
                                      const nlohmann::json& catalog_map,
                                      const MonteCarloConfig& mc_config) const;

private:
    const PluginRegistry& registry_;
    ScenarioAssemblerFn assembler_;
};

}  // namespace sim_core
