#pragma once

#include "sim_core/decision.hpp"
#include "sim_core/entity.hpp"
#include "sim_core/registry.hpp"
#include "sim_core/sim_engine.hpp"

#include <nlohmann/json.hpp>

namespace cuas {

// Register all C-UAS movers, sensors, effectors, damage models, and decision makers into sim_core.
void register_cuas_plugin(sim_core::PluginRegistry& registry);

// Standard scenario assembler callback converting scenario JSON + catalog map into live entities.
void assemble_cuas_scenario(
    const nlohmann::json& scenario_config,
    const nlohmann::json& catalog_map,
    const sim_core::PluginRegistry& registry,
    const sim_core::ISpatialWorld& world,
    sim_core::EnvironmentState& env,
    sim_core::EntityManager& entities,
    sim_core::Vec3& protected_center_enu,
    double& max_duration_s,
    std::string& epoch_utc);

// Helper shared by missile mover & tests: continuous closest point of approach between two linear segments.
struct CpaResult {
    double s{0.0};            // Fraction in [0, 1] along step
    double miss_distance_m{0.0};
    sim_core::Vec3 point_a{sim_core::Vec3::Zero()};
    sim_core::Vec3 point_b{sim_core::Vec3::Zero()};
};

CpaResult compute_segment_cpa(const sim_core::Vec3& a0, const sim_core::Vec3& a1,
                              const sim_core::Vec3& b0, const sim_core::Vec3& b1);

// Helper to intersect ray with AABB in local frame (used by laser beam & component vulnerability).
bool ray_intersect_aabb(const sim_core::Vec3& origin, const sim_core::Vec3& dir,
                        const sim_core::Aabb& box, double max_t, double& out_t);

// Builds a live guided missile entity directly (used by launcher effector and unit tests).
std::unique_ptr<sim_core::Entity> spawn_micro_missile_entity(
    sim_core::EntityId launcher_id,
    const std::string& effector_id,
    const sim_core::Vec3& launch_pos_enu,
    const sim_core::Vec3& launch_vel_enu,
    sim_core::EntityId target_entity_id,
    const sim_core::Vec3& initial_target_pos,
    const nlohmann::json& params);

}  // namespace cuas
