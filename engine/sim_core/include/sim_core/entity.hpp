#pragma once

#include "sim_core/event_bus.hpp"
#include "sim_core/rng.hpp"
#include "sim_core/spatial_world.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace sim_core {

class Entity;
class EntityManager;
struct TrackState;
struct EffectorStatus;
class IDecisionMaker;

struct EngagementOrder {
    std::string effector_id;
    TrackId target_track_id{0};
    enum class Action : uint8_t { ENGAGE = 0, HOLD_FIRE = 1, CEASE_FIRE = 2, RE_ENGAGE = 3 };
    Action action{Action::HOLD_FIRE};
};

class IMover {
public:
    virtual ~IMover() = default;
    virtual std::string type_name() const = 0;
    virtual void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
                      const ISpatialWorld& world, const EnvironmentState& env,
                      const EntityManager& snapshot, DeterministicRng& rng,
                      EventBus& events, InteractionBus& interactions) = 0;
    // Return true if entity needs high-rate 1 ms RK4 sub-stepping near hostile targets
    virtual bool requires_substep() const { return false; }
    virtual EntityId target_entity_id() const { return 0; }
    virtual double last_miss_distance_m() const { return -1.0; }
    virtual std::string state_tag() const { return "ACTIVE"; }
    virtual void on_damage_state_changed(DamageLevel level, const std::string& reason) {
        (void)level; (void)reason;
    }
    virtual void on_soft_kill_command(const std::string& mode) { (void)mode; }
};

class ISensor {
public:
    virtual ~ISensor() = default;
    virtual std::string type_name() const = 0;
    virtual void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
                      const ISpatialWorld& world, const EnvironmentState& env,
                      const EntityManager& snapshot, DeterministicRng& rng,
                      std::vector<TrackState>& track_pool,
                      EventBus& events,
                      std::vector<VisualPrimitive>& visuals) = 0;
};

class IEffector {
public:
    virtual ~IEffector() = default;
    virtual std::string effector_id() const = 0;
    virtual std::string type_name() const = 0;
    virtual EffectorStatus status() const = 0;
    virtual void apply_order(const EngagementOrder& order) = 0;
    virtual void step(Entity& self, SimTimeUs t_us, SimTimeUs dt_us,
                      const ISpatialWorld& world, const EnvironmentState& env,
                      const EntityManager& snapshot,
                      const std::vector<TrackState>& tracks,
                      DeterministicRng& rng,
                      EntityManager& world_entities,
                      InteractionBus& interactions,
                      EventBus& events,
                      std::vector<VisualPrimitive>& visuals) = 0;
};

class IDamageModel {
public:
    virtual ~IDamageModel() = default;
    virtual std::string type_name() const = 0;
    virtual void apply_interaction(Entity& self, const InteractionPacket& pkt,
                                   DeterministicRng& rng, EventBus& events) = 0;
    virtual void passive_step(Entity& self, SimTimeUs dt_us, const EnvironmentState& env) {
        (void)self; (void)dt_us; (void)env;
    }
    virtual DamageLevel damage_level() const = 0;
    virtual std::string killed_component() const = 0;
    virtual nlohmann::json component_health_json() const { return nlohmann::json::object(); }
};

struct EntitySnapshot {
    EntityId id{0};
    std::string name;
    std::string model_id;
    std::string role;
    std::string faction;
    TransformENU transform;
    bool alive{true};
    bool is_external{false};
    DamageLevel damage_level{DamageLevel::L0_NONE};
    double rcs_m2{0.02};
    double visual_size_m{0.45};
    double thermal_contrast_k{10.0};
    std::map<std::string, Aabb> component_boxes_body;
};

class Entity {
public:
    EntityId id{0};
    std::string name;
    std::string model_id;
    std::string role;      // platform, uav, missile, interceptor
    std::string faction;   // blue, red, neutral
    std::string glb_asset;
    MeshAxisFix mesh_axis_fix;

    TransformENU transform;
    TransformENU prev_transform;
    bool alive{true};
    bool is_external{false};
    DamageLevel damage_level{DamageLevel::L0_NONE};
    std::string state_tag{"ACTIVE"};
    std::string killed_component;
    double rcs_m2{0.02};
    double visual_size_m{0.45};
    double thermal_contrast_k{10.0};
    std::map<std::string, Aabb> component_boxes_body;

    // Optional attached components (extensible entity-component composition)
    std::unique_ptr<IMover> mover;
    std::vector<std::unique_ptr<ISensor>> sensors;
    std::vector<std::unique_ptr<IEffector>> effectors;
    std::unique_ptr<IDamageModel> damage_model;
    std::unique_ptr<IDecisionMaker> decision_maker;

    // Generic properties bag for custom plugins
    nlohmann::json properties = nlohmann::json::object();

    Entity() = default;
    ~Entity();
    Entity(Entity&&) noexcept = default;
    Entity& operator=(Entity&&) noexcept = default;
    Entity(const Entity&) = delete;
    Entity& operator=(const Entity&) = delete;

    EntitySnapshot make_snapshot() const;
};

class EntityManager {
public:
    Entity& create_entity(const std::string& name,
                          const std::string& role,
                          const std::string& faction);
    Entity& upsert_external_entity(EntityId requested_id,
                                   const std::string& name,
                                   const std::string& role,
                                   const std::string& faction);

    Entity* find(EntityId id);
    const Entity* find(EntityId id) const;

    // Always ordered ascending by EntityId for strict determinism
    std::vector<Entity*> all_sorted();
    std::vector<const Entity*> all_sorted() const;

    void capture_snapshots();
    const std::vector<EntitySnapshot>& snapshots() const { return snapshots_; }
    const EntitySnapshot* find_snapshot(EntityId id) const;

    // Move queued spawns (e.g., launched missiles) into active entity map at phase barrier
    void flush_pending_spawns();
    Entity& queue_spawn(std::unique_ptr<Entity> ent);

    void clear();
    size_t count() const { return entities_.size(); }

private:
    EntityId next_id_{1};
    std::map<EntityId, std::unique_ptr<Entity>> entities_;
    std::vector<std::unique_ptr<Entity>> pending_spawns_;
    std::vector<EntitySnapshot> snapshots_;
};

}  // namespace sim_core
