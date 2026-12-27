#include "sim_core/entity.hpp"
#include "sim_core/decision.hpp"

#include <algorithm>

namespace sim_core {

Entity::~Entity() = default;

EntitySnapshot Entity::make_snapshot() const {
    EntitySnapshot snap;
    snap.id = id;
    snap.name = name;
    snap.model_id = model_id;
    snap.role = role;
    snap.faction = faction;
    snap.transform = transform;
    snap.alive = alive;
    snap.is_external = is_external;
    snap.damage_level = damage_level;
    snap.rcs_m2 = rcs_m2;
    snap.visual_size_m = visual_size_m;
    snap.thermal_contrast_k = thermal_contrast_k;
    snap.component_boxes_body = component_boxes_body;
    return snap;
}

Entity& EntityManager::create_entity(const std::string& name,
                                     const std::string& role,
                                     const std::string& faction) {
    auto ent = std::make_unique<Entity>();
    ent->id = next_id_++;
    ent->name = name;
    ent->role = role;
    ent->faction = faction;
    Entity* raw = ent.get();
    entities_[ent->id] = std::move(ent);
    return *raw;
}

Entity& EntityManager::upsert_external_entity(EntityId requested_id,
                                              const std::string& name,
                                              const std::string& role,
                                              const std::string& faction) {
    if (requested_id == 0) requested_id = next_id_++;
    if (requested_id >= next_id_) next_id_ = requested_id + 1;
    auto it = entities_.find(requested_id);
    if (it != entities_.end()) {
        return *(it->second);
    }
    auto ent = std::make_unique<Entity>();
    ent->id = requested_id;
    ent->name = name;
    ent->role = role;
    ent->faction = faction;
    ent->is_external = true;
    Entity* raw = ent.get();
    entities_[requested_id] = std::move(ent);
    return *raw;
}

Entity* EntityManager::find(EntityId id) {
    auto it = entities_.find(id);
    return it == entities_.end() ? nullptr : it->second.get();
}

const Entity* EntityManager::find(EntityId id) const {
    auto it = entities_.find(id);
    return it == entities_.end() ? nullptr : it->second.get();
}

std::vector<Entity*> EntityManager::all_sorted() {
    std::vector<Entity*> out;
    out.reserve(entities_.size());
    for (auto& [id, ptr] : entities_) out.push_back(ptr.get());
    return out;
}

std::vector<const Entity*> EntityManager::all_sorted() const {
    std::vector<const Entity*> out;
    out.reserve(entities_.size());
    for (const auto& [id, ptr] : entities_) out.push_back(ptr.get());
    return out;
}

void EntityManager::capture_snapshots() {
    snapshots_.clear();
    snapshots_.reserve(entities_.size());
    for (const auto& [id, ptr] : entities_) {
        snapshots_.push_back(ptr->make_snapshot());
    }
}

const EntitySnapshot* EntityManager::find_snapshot(EntityId id) const {
    auto it = std::lower_bound(
        snapshots_.begin(), snapshots_.end(), id,
        [](const EntitySnapshot& s, EntityId key) { return s.id < key; });
    if (it != snapshots_.end() && it->id == id) return &(*it);
    return nullptr;
}

Entity& EntityManager::queue_spawn(std::unique_ptr<Entity> ent) {
    if (ent->id == 0) ent->id = next_id_++;
    Entity* raw = ent.get();
    pending_spawns_.push_back(std::move(ent));
    return *raw;
}

void EntityManager::flush_pending_spawns() {
    for (auto& ent : pending_spawns_) {
        if (ent->id == 0) ent->id = next_id_++;
        if (ent->id >= next_id_) next_id_ = ent->id + 1;
        entities_[ent->id] = std::move(ent);
    }
    pending_spawns_.clear();
}

void EntityManager::clear() {
    entities_.clear();
    pending_spawns_.clear();
    snapshots_.clear();
    next_id_ = 1;
}

}  // namespace sim_core
