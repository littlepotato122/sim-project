#include "cuas/cuas_plugin.hpp"
#include "sim_core/sim_engine.hpp"

#include <gtest/gtest.h>
#include <cmath>

using namespace sim_core;

TEST(WeaponsTest, SegmentCpaComputesExactSubstepMissDistance) {
    // Fast crossing segments that would tunnel under naive discrete sampling
    const auto cpa = cuas::compute_segment_cpa(
        Vec3(-50.0, 0.0, 0.0), Vec3(50.0, 0.0, 0.0),
        Vec3(0.0, -2.0, 1.5), Vec3(0.0, 2.0, 1.5));
    EXPECT_NEAR(cpa.s, 0.5, 1e-6);
    EXPECT_NEAR(cpa.miss_distance_m, 1.5, 1e-6);
}

TEST(WeaponsTest, MicroMissileRk4PnInterceptsTargetWithSmallMiss) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = std::make_shared<SpatialWorld>(SpatialWorld::make_flat({31.2, 103.5, 0.0}, 0.0));

    EntityManager em;
    auto& uav = em.create_entity("uav", "uav", "red");
    uav.transform.pos = Vec3(850.0, 120.0, 140.0);
    uav.transform.vel = Vec3(-16.0, -2.0, 0.0);
    uav.mover = reg.create_mover("uav_multirotor", {
        {"speed_mps", 16.0}, {"waypoints_agl", false},
        {"waypoints_enu", {{850.0, 120.0, 140.0}, {0.0, 0.0, 100.0}}}
    });
    auto msl = cuas::spawn_micro_missile_entity(
        1, "msl_1", Vec3(0.0, 0.0, 5.0), Vec3(50.0, 8.0, 15.0), uav.id, uav.transform.pos,
        {{"fuze_radius_m", 5.0}, {"boost_thrust_n", 460.0}, {"max_lateral_g", 26.0}, {"pn_gain", 4.0}});
    const EntityId mid = em.queue_spawn(std::move(msl)).id;
    em.flush_pending_spawns();

    DeterministicRng rng(7);
    EventBus ev;
    InteractionBus ib;
    for (int step = 0; step < 600; ++step) {
        em.capture_snapshots();
        for (Entity* e : em.all_sorted()) {
            if (e->alive && e->mover) {
                e->mover->step(*e, step * kBaseStepUs, kBaseStepUs, *world, EnvironmentState{}, em, rng, ev, ib);
            }
        }
        const Entity* me = em.find(mid);
        if (me && !me->alive) break;
    }

    const Entity* me = em.find(mid);
    ASSERT_NE(me, nullptr);
    EXPECT_FALSE(me->alive);
    ASSERT_GE(me->mover->last_miss_distance_m(), 0.0);
    EXPECT_LE(me->mover->last_miss_distance_m(), 6.0);
}

TEST(WeaponsTest, LaserOccludedByBuildingAndInterruptsHeatDeposit) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);

    BuildingFootprint bldg;
    bldg.id = "wall";
    bldg.base_z = 0.0;
    bldg.roof_z = 60.0;
    bldg.polygon_enu = {{90.0, -40.0}, {110.0, -40.0}, {110.0, 40.0}, {90.0, 40.0}};
    auto world = SpatialWorld::make_flat({30.6, 104.0, 0.0}, 0.0, LandCover::URBAN, {bldg});

    auto check_packets = [&](double target_z) -> size_t {
        EntityManager em;
        auto& def = em.create_entity("def", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 5.0);
        auto eff = reg.create_effector("laser_hel", "hel_1", {{"power_w", 10000.0}, {"max_range_m", 1500.0}});
        eff->apply_order(EngagementOrder{"hel_1", 1, EngagementOrder::Action::ENGAGE});
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(200.0, 0.0, target_z);
        em.capture_snapshots();

        TrackState tr;
        tr.track_id = 1; tr.associated_entity_id = uav.id; tr.confirmed = true; tr.pos_enu = uav.transform.pos;
        DeterministicRng rng(1);
        InteractionBus ib; EventBus ev; std::vector<VisualPrimitive> vis;
        eff->step(def, 10'000, 10'000, world, EnvironmentState{}, em, {tr}, rng, em, ib, ev, vis);
        return ib.drain_sorted().size();
    };

    EXPECT_EQ(check_packets(25.0), 0u);   // Blocked by 60m building (ray z=15m at x=100)
    EXPECT_EQ(check_packets(130.0), 1u);  // Clear above 60m building roof (ray z=67.5m at x=100)
}

TEST(InvarianceTest, SpeedScale1x20xAndHeadlessProduceBitIdenticalResults) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = std::make_shared<SpatialWorld>(SpatialWorld::make_flat({31.2, 103.5, 0.0}, 800.0, LandCover::OPEN_PLAIN));

    nlohmann::json catalog_map = {
        {"uav_q", {{"id", "uav_q"}, {"model_type", "uav_multirotor"}, {"params", {{"speed_mps", 18.0}, {"rcs_m2", 0.03}}}}},
        {"rad", {{"id", "rad"}, {"model_type", "radar_eq"}, {"params", {{"tx_power_w", 100.0}, {"m_confirm", 3}}}}},
        {"eo", {{"id", "eo"}, {"model_type", "eoir_tracker"}, {"params", {{"max_range_m", 2500.0}}}}},
        {"msl", {{"id", "msl"}, {"model_type", "micro_missile"}, {"params", {{"ammo", 4}, {"fuze_radius_m", 5.0}}}}}
    };
    nlohmann::json sc = {
        {"name", "Speed Invariance Test"},
        {"max_duration_s", 22.0},
        {"protected_center_enu", {0.0, 0.0, 800.0}},
        {"environment", {{"wind_enu_mps", {2.0, -1.0, 0.0}}, {"visibility_km", 10.0}, {"is_daytime", true}}},
        {"defenders", {{
            {"name", "Truck"}, {"mover_type", "ground_route"},
            {"waypoints_enu", {{0.0, -200.0}, {0.0, 300.0}}}, {"speed_mps", 10.0},
            {"sensors", {"rad", "eo"}}, {"weapons", {"msl"}},
            {"roe", {{"weapon_priority", {"micro_missile"}}, {"use_observed_bda", true}}}
        }}},
        {"targets", {{
            {"name", "UAV"}, {"model_id", "uav_q"},
            {"waypoints_agl", true}, {"waypoints_enu", {{650.0, 200.0, 60.0}, {0.0, 0.0, 30.0}}}
        }}}
    };

    auto run_paced = [&](DetailLevel dl, double time_scale, int steps_per_burst) -> TrialMetrics {
        SimEngine eng(reg, world);
        eng.set_assembler(cuas::assemble_cuas_scenario);
        eng.set_detail_level(dl);
        eng.set_time_scale(time_scale);
        eng.load_scenario(sc, catalog_map, 7777ULL);
        while (!eng.is_finished()) {
            for (int i = 0; i < steps_per_burst && !eng.is_finished(); ++i) {
                eng.step_once();
            }
        }
        return eng.collect_metrics(0);
    };

    const TrialMetrics m_1x = run_paced(DetailLevel::FULL, 1.0, 1);
    const TrialMetrics m_20x = run_paced(DetailLevel::FAST, 20.0, 40);
    const TrialMetrics m_headless = run_paced(DetailLevel::HEADLESS, 100.0, 10000);

    EXPECT_TRUE(m_1x.detected);
    EXPECT_DOUBLE_EQ(m_1x.detect_time_s, m_20x.detect_time_s);
    EXPECT_DOUBLE_EQ(m_1x.detect_time_s, m_headless.detect_time_s);
    EXPECT_DOUBLE_EQ(m_1x.first_engage_time_s, m_20x.first_engage_time_s);
    EXPECT_DOUBLE_EQ(m_1x.first_engage_time_s, m_headless.first_engage_time_s);
    EXPECT_DOUBLE_EQ(m_1x.miss_distance_m, m_20x.miss_distance_m);
    EXPECT_DOUBLE_EQ(m_1x.miss_distance_m, m_headless.miss_distance_m);
    EXPECT_DOUBLE_EQ(m_1x.kill_time_s, m_20x.kill_time_s);
    EXPECT_DOUBLE_EQ(m_1x.kill_time_s, m_headless.kill_time_s);
    EXPECT_EQ(m_1x.max_damage_level, m_20x.max_damage_level);
    EXPECT_EQ(m_1x.max_damage_level, m_headless.max_damage_level);
    EXPECT_EQ(m_1x.killed_component, m_headless.killed_component);
}

TEST(WeaponsTest, WeibullThermalHazardIsConsistentAcrossTimeSteps) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);

    auto run_burn_trials = [&](double dt_s, int n_trials) -> double {
        int killed = 0;
        for (int t = 0; t < n_trials; ++t) {
            EntityManager em;
            auto& uav = em.create_entity("uav", "uav", "red");
            uav.damage_model = reg.create_damage_model("uav_component_tree", nlohmann::json::object());
            DeterministicRng rng(1000 + t);
            EventBus ev;

            // Deposit initial heat to reach ratio = 0.85 (threshold for propulsion is 260 J/cm2)
            InteractionPacket init;
            init.timestamp_us = 0;
            init.target_entity_id = uav.id;
            init.effector_id = "hel_test";
            init.effect_type = EffectType::THERMAL_DEPOSIT;
            init.component_id = "propulsion";
            init.payload = {{"energy_j_cm2", 221.0}, {"dt_s", 0.0}};
            uav.damage_model->apply_interaction(uav, init, rng, ev);

            // Dwell for 0.5 s with zero additional heat at step size dt_s
            const int steps = static_cast<int>(std::round(0.5 / dt_s));
            for (int i = 0; i < steps; ++i) {
                InteractionPacket dwell = init;
                dwell.timestamp_us = static_cast<SimTimeUs>((i + 1) * dt_s * 1e6);
                dwell.payload = {{"energy_j_cm2", 0.0}, {"dt_s", dt_s}};
                uav.damage_model->apply_interaction(uav, dwell, rng, ev);
            }
            if (static_cast<int>(uav.damage_model->damage_level()) >= static_cast<int>(DamageLevel::L2_MISSION_KILL)) {
                killed++;
            }
        }
        return static_cast<double>(killed) / static_cast<double>(n_trials);
    };

    const double p_10ms = run_burn_trials(0.01, 400);
    const double p_50ms = run_burn_trials(0.05, 400);
    // Theoretical P = 1 - exp(-(0.85^5 * 1.15) * 0.5) ~= 0.225
    EXPECT_NEAR(p_10ms, 0.225, 0.07);
    EXPECT_NEAR(p_50ms, 0.225, 0.07);
    EXPECT_NEAR(p_10ms, p_50ms, 0.09);
}
