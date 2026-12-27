#include "cuas/cuas_plugin.hpp"

#include "sim_core/decision.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace cuas {

using namespace sim_core;

namespace {

// Rule-based multi-target weapon-target assigner honoring ROE priorities & sensor-observed BDA.
class RuleBasedAssigner : public IDecisionMaker {
public:
    explicit RuleBasedAssigner(const nlohmann::json&) {}

    std::string type_name() const override { return "rule_based_roe"; }

    std::vector<EngagementOrder> decide(const DecisionContext& ctx) override {
        std::vector<EngagementOrder> orders;

        if (ctx.roe.hold_fire) {
            for (const auto& eff : ctx.effectors) {
                orders.push_back(EngagementOrder{eff.effector_id, 0, EngagementOrder::Action::HOLD_FIRE});
            }
            return orders;
        }

        // Deduplicate tracks by associated target entity; NEVER let ALIVE overwrite CONFIRMED_NEUTRALIZED
        std::map<EntityId, const TrackState*> best_by_entity;
        std::set<EntityId> neutralized_entities;
        for (const auto& tr : ctx.perceived_tracks) {
            if (!tr.confirmed) continue;
            if (tr.observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED) {
                neutralized_entities.insert(tr.associated_entity_id);
            }
            auto it = best_by_entity.find(tr.associated_entity_id);
            if (it == best_by_entity.end()) {
                best_by_entity[tr.associated_entity_id] = &tr;
            } else if (tr.observed_bda == ObservedBdaState::CONFIRMED_NEUTRALIZED) {
                best_by_entity[tr.associated_entity_id] = &tr;
            } else if (it->second->observed_bda != ObservedBdaState::CONFIRMED_NEUTRALIZED &&
                       tr.locked && !it->second->locked) {
                best_by_entity[tr.associated_entity_id] = &tr;
            }
        }

        // Build threat list sorted by proximity to protected center
        std::vector<const TrackState*> active_threats;
        std::set<std::string> ceasefire_issued;
        for (const auto& tr : ctx.perceived_tracks) {
            if (ctx.roe.use_observed_bda && neutralized_entities.count(tr.associated_entity_id)) {
                for (const auto& eff : ctx.effectors) {
                    orders.push_back(EngagementOrder{eff.effector_id, tr.track_id,
                                                     EngagementOrder::Action::CEASE_FIRE});
                    ceasefire_issued.insert(eff.effector_id);
                }
            }
        }
        for (const auto& [eid, tr] : best_by_entity) {
            if (ctx.roe.use_observed_bda && neutralized_entities.count(eid)) continue;
            active_threats.push_back(tr);
        }

        std::sort(active_threats.begin(), active_threats.end(),
                  [&ctx](const TrackState* a, const TrackState* b) {
                      const double da = (a->pos_enu - ctx.roe.protected_center_enu).norm();
                      const double db = (b->pos_enu - ctx.roe.protected_center_enu).norm();
                      return da < db;
                  });

        auto is_enabled = [&ctx](const EffectorStatus& eff) {
            if (ctx.roe.enabled_effectors.empty()) return true;
            return std::find(ctx.roe.enabled_effectors.begin(),
                             ctx.roe.enabled_effectors.end(),
                             eff.effector_id) != ctx.roe.enabled_effectors.end() ||
                   std::find(ctx.roe.enabled_effectors.begin(),
                             ctx.roe.enabled_effectors.end(),
                             eff.effector_type) != ctx.roe.enabled_effectors.end();
        };

        auto priority_of = [&ctx](const EffectorStatus& eff) {
            for (size_t i = 0; i < ctx.roe.weapon_priority.size(); ++i) {
                if (ctx.roe.weapon_priority[i] == eff.effector_type ||
                    ctx.roe.weapon_priority[i] == eff.effector_id) {
                    return static_cast<int>(i);
                }
            }
            return eff.priority + 100;
        };

        std::vector<const EffectorStatus*> sorted_eff;
        for (const auto& eff : ctx.effectors) {
            if (is_enabled(eff)) sorted_eff.push_back(&eff);
        }
        std::sort(sorted_eff.begin(), sorted_eff.end(),
                  [&](const EffectorStatus* a, const EffectorStatus* b) {
                      return priority_of(*a) < priority_of(*b);
                  });

        // Assign each effector to highest-priority in-range active threat honoring salvo & cooldown ROE
        const SimTimeUs cooldown_us = sec_to_us(std::max(0.0, ctx.roe.reengage_cooldown_s));
        for (const EffectorStatus* eff : sorted_eff) {
            if (eff->ammo_remaining == 0 || !eff->ready) continue;
            bool assigned = false;
            for (const TrackState* tr : active_threats) {
                const double range = (tr->pos_enu - ctx.defender_pos_enu).norm();
                if (range < eff->min_range_m || range > eff->max_range_m) continue;
                const auto key = std::make_pair(eff->effector_id, tr->associated_entity_id);
                if (eff->effector_type == "micro_missile") {
                    const int fired = salvo_counts_[key];
                    if (ctx.roe.max_salvo_per_target > 0 && fired >= ctx.roe.max_salvo_per_target) {
                        continue;
                    }
                    auto lit = last_engage_us_.find(key);
                    if (lit != last_engage_us_.end() && (ctx.sim_time_us - lit->second) < cooldown_us) {
                        continue;
                    }
                }
                orders.push_back(EngagementOrder{
                    eff->effector_id, tr->track_id, EngagementOrder::Action::ENGAGE
                });
                assigned = true;
                break;
            }
            if (!assigned && !ceasefire_issued.count(eff->effector_id)) {
                orders.push_back(EngagementOrder{eff->effector_id, 0, EngagementOrder::Action::HOLD_FIRE});
            }
        }
        // Cache track->entity map for notify_engagement_event
        for (const auto& tr : ctx.perceived_tracks) {
            track_to_entity_[tr.track_id] = tr.associated_entity_id;
        }
        return orders;
    }

    void notify_engagement_event(TrackId track_id, const std::string& effector_id,
                                 SimTimeUs t_us, const std::string& event_type) override {
        if (event_type == "LAUNCH") {
            auto it = track_to_entity_.find(track_id);
            const EntityId eid = (it != track_to_entity_.end()) ? it->second : track_id;
            const auto key = std::make_pair(effector_id, eid);
            salvo_counts_[key]++;
            last_engage_us_[key] = t_us;
        }
    }

private:
    std::map<TrackId, EntityId> track_to_entity_;
    std::map<std::pair<std::string, EntityId>, int> salvo_counts_;
    std::map<std::pair<std::string, EntityId>, SimTimeUs> last_engage_us_;
};

}  // namespace

void register_decision_makers(PluginRegistry& registry) {
    registry.register_decision_maker("rule_based_roe", [](const nlohmann::json& p) {
        return std::make_unique<RuleBasedAssigner>(p);
    });
}

}  // namespace cuas
