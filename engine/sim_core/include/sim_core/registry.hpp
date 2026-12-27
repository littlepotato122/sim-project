#pragma once

#include "sim_core/decision.hpp"
#include "sim_core/entity.hpp"

#include <nlohmann/json.hpp>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace sim_core {

using MoverFactory = std::function<std::unique_ptr<IMover>(const nlohmann::json& params)>;
using SensorFactory = std::function<std::unique_ptr<ISensor>(const nlohmann::json& params)>;
using EffectorFactory = std::function<std::unique_ptr<IEffector>(const std::string& id, const nlohmann::json& params)>;
using DamageModelFactory = std::function<std::unique_ptr<IDamageModel>(const nlohmann::json& params)>;
using DecisionMakerFactory = std::function<std::unique_ptr<IDecisionMaker>(const nlohmann::json& params)>;

// Extension point: new business plugins register their factories here without modifying sim_core.
class PluginRegistry {
public:
    void register_mover(const std::string& type, MoverFactory f) { movers_[type] = std::move(f); }
    void register_sensor(const std::string& type, SensorFactory f) { sensors_[type] = std::move(f); }
    void register_effector(const std::string& type, EffectorFactory f) { effectors_[type] = std::move(f); }
    void register_damage_model(const std::string& type, DamageModelFactory f) { damage_[type] = std::move(f); }
    void register_decision_maker(const std::string& type, DecisionMakerFactory f) { decisions_[type] = std::move(f); }

    std::unique_ptr<IMover> create_mover(const std::string& type, const nlohmann::json& params) const {
        auto it = movers_.find(type);
        return it == movers_.end() ? nullptr : it->second(params);
    }
    std::unique_ptr<ISensor> create_sensor(const std::string& type, const nlohmann::json& params) const {
        auto it = sensors_.find(type);
        return it == sensors_.end() ? nullptr : it->second(params);
    }
    std::unique_ptr<IEffector> create_effector(const std::string& type, const std::string& id,
                                               const nlohmann::json& params) const {
        auto it = effectors_.find(type);
        return it == effectors_.end() ? nullptr : it->second(id, params);
    }
    std::unique_ptr<IDamageModel> create_damage_model(const std::string& type, const nlohmann::json& params) const {
        auto it = damage_.find(type);
        return it == damage_.end() ? nullptr : it->second(params);
    }
    std::unique_ptr<IDecisionMaker> create_decision_maker(const std::string& type, const nlohmann::json& params) const {
        auto it = decisions_.find(type);
        return it == decisions_.end() ? nullptr : it->second(params);
    }

    std::vector<std::string> mover_types() const { return keys(movers_); }
    std::vector<std::string> sensor_types() const { return keys(sensors_); }
    std::vector<std::string> effector_types() const { return keys(effectors_); }
    std::vector<std::string> damage_model_types() const { return keys(damage_); }
    std::vector<std::string> decision_maker_types() const { return keys(decisions_); }

private:
    template <typename Map>
    static std::vector<std::string> keys(const Map& m) {
        std::vector<std::string> out;
        out.reserve(m.size());
        for (const auto& [k, v] : m) out.push_back(k);
        return out;
    }

    std::map<std::string, MoverFactory> movers_;
    std::map<std::string, SensorFactory> sensors_;
    std::map<std::string, EffectorFactory> effectors_;
    std::map<std::string, DamageModelFactory> damage_;
    std::map<std::string, DecisionMakerFactory> decisions_;
};

}  // namespace sim_core
