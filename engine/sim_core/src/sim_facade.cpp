#include "sim_core/sim_facade.hpp"

namespace sim_core {

SimFacade::SimFacade(const PluginRegistry& registry, ScenarioAssemblerFn assembler)
    : registry_(registry), assembler_(std::move(assembler)) {}

SimFacade::SingleRunResult SimFacade::run_single(std::shared_ptr<const ISpatialWorld> world,
                                                 const nlohmann::json& scenario_config,
                                                 const nlohmann::json& catalog_map,
                                                 uint64_t seed,
                                                 bool export_czml) const {
    SimEngine engine(registry_, std::move(world));
    engine.set_assembler(assembler_);
    engine.set_detail_level(DetailLevel::HEADLESS);
    engine.set_record_czml(export_czml);
    engine.load_scenario(scenario_config, catalog_map, seed);

    SingleRunResult out;
    out.metrics = engine.run_to_completion(0);
    if (export_czml) {
        out.czml = engine.export_czml();
    }
    return out;
}

MonteCarloSummary SimFacade::run_monte_carlo(std::shared_ptr<const ISpatialWorld> world,
                                             const nlohmann::json& scenario_config,
                                             const nlohmann::json& catalog_map,
                                             const MonteCarloConfig& mc_config) const {
    return MonteCarloRunner::run(registry_, assembler_, std::move(world),
                                 scenario_config, catalog_map, mc_config);
}

}  // namespace sim_core
