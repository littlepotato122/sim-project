#include "cuas/cuas_plugin.hpp"
#include "sim_integration/adapters.hpp"
#include "sim_storage/sqlite_repository.hpp"

#include <gtest/gtest.h>
#include <filesystem>

using namespace sim_core;

TEST(StorageTest, SqliteCrudAndBatchInsert) {
    sim_storage::SqliteRepository repo(":memory:");

    sim_storage::CatalogItem item;
    item.id = "custom_laser";
    item.category = "weapon";
    item.model_type = "laser_hel";
    item.name = "自定义20kW激光";
    item.is_builtin = false;
    item.glb_asset = "defense_station.glb";
    item.params = {{"power_w", 20000.0}};
    ASSERT_TRUE(repo.upsert_catalog_item(item));

    auto fetched = repo.get_catalog_item("custom_laser");
    ASSERT_TRUE(fetched.has_value());
    EXPECT_DOUBLE_EQ(fetched->params["power_w"].get<double>(), 20000.0);

    sim_storage::SimulationRunRecord run;
    run.id = "run_test_1";
    run.scenario_id = "sc1";
    run.run_mode = "MONTE_CARLO";
    run.total_trials = 2;
    run.master_seed = 42;
    run.status = "COMPLETED";
    ASSERT_TRUE(repo.create_run(run));

    std::vector<sim_storage::TrialDbRecord> rows;
    for (int i = 0; i < 2; ++i) {
        sim_storage::TrialDbRecord t;
        t.run_id = run.id; t.trial_index = i; t.trial_seed = 100 + i;
        t.detected = true; t.damage_level = "L3_CATASTROPHIC_KILL";
        rows.push_back(t);
    }
    ASSERT_TRUE(repo.insert_trial_batch(rows));
    EXPECT_EQ(repo.list_trials(run.id, 10, 0).size(), 2u);
    ASSERT_TRUE(repo.delete_catalog_item("custom_laser"));
    EXPECT_FALSE(repo.get_catalog_item("custom_laser").has_value());
}

TEST(IntegrationTest, DisCodecRoundTripAndLoopbackAdapter) {
    sim_integration::DisEntityStatePdu in;
    in.site_id = 7; in.app_id = 3; in.entity_id = 42; in.timestamp = 987654;
    in.ecef_x = -1234567.89; in.ecef_y = 5432109.12; in.ecef_z = 3210987.65;
    in.vel_x = 12.5f; in.vel_y = -6.25f; in.vel_z = 1.0f;

    auto bytes = sim_integration::DisCodec::encode_entity_state(in);
    sim_integration::DisEntityStatePdu out;
    ASSERT_TRUE(sim_integration::DisCodec::decode_entity_state(bytes, out));
    EXPECT_EQ(out.entity_id, 42);
    EXPECT_DOUBLE_EQ(out.ecef_x, in.ecef_x);
    EXPECT_FLOAT_EQ(out.vel_y, in.vel_y);

    sim_integration::DisFirePdu fire_in;
    fire_in.firing_entity_id = 1; fire_in.target_entity_id = 2; fire_in.munition_id = 99;
    fire_in.ecef_x = 100.5;
    sim_integration::DisFirePdu fire_out;
    ASSERT_TRUE(sim_integration::DisCodec::decode_fire(sim_integration::DisCodec::encode_fire(fire_in), fire_out));
    EXPECT_EQ(fire_out.munition_id, 99);

    // Loopback external entity injection during Phase 1
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = std::make_shared<SpatialWorld>(SpatialWorld::make_flat({30.0, 104.0, 0.0}));
    SimEngine eng(reg, world);
    sim_integration::InMemoryLoopbackAdapter adapter;
    adapter.queue_entity_update({9001, "外部C2注入目标", "uav", "red", Vec3(300, 100, 50), Vec3(-5, 0, 0)});
    eng.set_external_adapter(&adapter);
    eng.load_scenario({{"name", "loopback"}, {"max_duration_s", 1.0}}, nlohmann::json::object(), 1);
    eng.step_once();
    EXPECT_NE(eng.entities().find(9001), nullptr);
    EXPECT_GT(adapter.published_event_count(), 0u);
}

TEST(MonteCarloTest, DeterministicRepeatabilityAcrossMultithreadedRuns) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = std::make_shared<SpatialWorld>(SpatialWorld::make_flat({31.2, 103.5, 0.0}, 800.0));
    nlohmann::json catalog = {
        {"uav_q", {{"id", "uav_q"}, {"model_type", "uav_multirotor"}, {"params", {{"speed_mps", 18.0}, {"rcs_m2", 0.03}}}}},
        {"rad", {{"id", "rad"}, {"model_type", "radar_eq"}, {"params", {{"tx_power_w", 90.0}, {"m_confirm", 3}}}}},
        {"msl", {{"id", "msl"}, {"model_type", "micro_missile"}, {"params", {{"ammo", 4}, {"fuze_radius_m", 5.0}}}}}
    };
    nlohmann::json sc = {
        {"name", "MC Test"},
        {"max_duration_s", 18.0},
        {"protected_center_enu", {0.0, 0.0, 800.0}},
        {"defenders", {{
            {"name", "Def"}, {"mover_type", "static_platform"}, {"pos_enu", {0.0, 0.0, 2.0}},
            {"sensors", {"rad"}}, {"weapons", {"msl"}},
            {"roe", {{"weapon_priority", {"micro_missile"}}}}
        }}},
        {"targets", {{
            {"name", "UAV"}, {"model_id", "uav_q"},
            {"waypoints_agl", true}, {"waypoints_enu", {{550.0, 0.0, 50.0}, {0.0, 0.0, 25.0}}}
        }}}
    };
    MonteCarloConfig cfg;
    cfg.num_trials = 24;
    cfg.num_threads = 4;
    cfg.master_seed = 2026;
    cfg.perturbations.azimuth_spread_deg = 30.0;

    auto s1 = MonteCarloRunner::run(reg, cuas::assemble_cuas_scenario, world, sc, catalog, cfg);
    auto s2 = MonteCarloRunner::run(reg, cuas::assemble_cuas_scenario, world, sc, catalog, cfg);

    EXPECT_EQ(s1.total_trials, 24);
    EXPECT_DOUBLE_EQ(s1.pd, s2.pd);
    EXPECT_DOUBLE_EQ(s1.pk_mission, s2.pk_mission);
    EXPECT_DOUBLE_EQ(s1.pk_hard, s2.pk_hard);
    EXPECT_DOUBLE_EQ(s1.mean_miss_distance_m, s2.mean_miss_distance_m);
}

TEST(IntegrationTest, BridgeJsonCodecMatchesExternalBridgeProto) {
    auto world = SpatialWorld::make_flat({31.2, 103.5, 0.0}, 800.0);

    EntityPoseSample pose;
    pose.id = 7; pose.name = "UAV-1"; pose.role = "uav"; pose.faction = "red"; pose.model_id = "uav_q";
    pose.lla = {31.201, 103.502, 860.0};
    pose.vel_enu = Vec3(-12.0, 3.0, 0.0);
    pose.orientation = Quat::Identity();
    pose.damage_level = DamageLevel::L2_MISSION_KILL;
    pose.state_tag = "HOVERING";
    auto es = sim_integration::BridgeJsonCodec::encode_entity_state(pose, "2026-06-01T00:00:00Z", 2'500'000);
    ASSERT_TRUE(es["timestamp"]["scenario_epoch_utc_ms"].is_number_integer());
    EXPECT_EQ(es["timestamp"]["scenario_epoch_utc_ms"].get<int64_t>(), 1780272000000LL);
    EXPECT_EQ(es["timestamp"]["sim_time_us"].get<int64_t>(), 2'500'000);
    EXPECT_EQ(es["damage_level"].get<int>(), 2);

    TrackState tr;
    tr.track_id = 101; tr.sensor_entity_id = 1; tr.sensor_type = "radar";
    tr.pos_enu = Vec3(300.0, 100.0, 850.0); tr.vel_enu = Vec3(-10.0, 0.0, 0.0);
    tr.snr_db = 14.5; tr.identification_prob = 0.8; tr.background_medium = RayMedium::TERRAIN;
    tr.observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
    auto tr_j = sim_integration::BridgeJsonCodec::encode_track_report(tr, world, "2026-06-01T00:00:00Z", 3'000'000);
    EXPECT_EQ(tr_j["observed_bda"].get<int>(), 2);
    EXPECT_EQ(tr_j["background_medium"].get<std::string>(), "TERRAIN");
    EXPECT_NEAR(tr_j["estimated_pose"]["lat_deg"].get<double>(), 31.2, 0.05);

    SimEvent ev{4'000'000, "DAMAGE", 2, 7, "hit", {
        {"effect_type", "KINETIC_IMPACT"}, {"component", "propulsion"},
        {"miss_m", 2.3}, {"p_hit", 0.91}, {"new_damage_level", "L3_CATASTROPHIC_KILL"}
    }};
    auto de = sim_integration::BridgeJsonCodec::encode_damage_event(ev, "2026-06-01T00:00:00Z");
    EXPECT_EQ(de["new_damage_level"].get<int>(), 3);
    EXPECT_DOUBLE_EQ(de["miss_distance_m"].get<double>(), 2.3);
    EXPECT_TRUE(de["detail_json"].is_string());

    sim_integration::BridgeCommandInject cmd_in{5'000'000, 1780272000000LL, "ASSIGN_ENGAGE", 1, "msl_1", 101, {{"salvo", 1}}};
    sim_integration::BridgeCommandInject cmd_out;
    ASSERT_TRUE(sim_integration::BridgeJsonCodec::decode_command_inject(
        sim_integration::BridgeJsonCodec::encode_command_inject(cmd_in), cmd_out));
    EXPECT_EQ(cmd_out.command_type, "ASSIGN_ENGAGE");
    EXPECT_EQ(cmd_out.payload["salvo"].get<int>(), 1);

    DecisionContext ctx;
    ctx.sim_time_us = 3'000'000; ctx.defender_id = 1; ctx.perceived_tracks = {tr};
    auto req = sim_integration::BridgeJsonCodec::encode_decision_request(ctx, world, "2026-06-01T00:00:00Z");
    EXPECT_EQ(req["perceived_tracks"].size(), 1u);
    EXPECT_TRUE(req["effectors_status_json"].is_string());

    auto orders = sim_integration::BridgeJsonCodec::decode_decision_response({
        {"orders", {{{"effector_id", "hel_1"}, {"target_track_id", 101}, {"action", "CEASE_FIRE"}}}}
    });
    ASSERT_EQ(orders.size(), 1u);
    EXPECT_EQ(orders[0].action, EngagementOrder::Action::CEASE_FIRE);
}

TEST(StorageTest, EnforcesUniqueTrialAndPreservesSummaryMetrics) {
    sim_storage::SqliteRepository repo(":memory:");
    sim_storage::SimulationRunRecord run;
    run.id = "run_unique"; run.scenario_id = "sc1"; run.run_mode = "MONTE_CARLO";
    run.total_trials = 2; run.master_seed = 99; run.status = "RUNNING";
    run.summary_metrics = {{"pk_mission", 0.75}};
    ASSERT_TRUE(repo.create_run(run));

    // Empty summary update must preserve existing summary_metrics_json
    ASSERT_TRUE(repo.update_run_progress(run.id, 1, "RUNNING"));
    auto r1 = repo.get_run(run.id);
    ASSERT_TRUE(r1.has_value());
    EXPECT_DOUBLE_EQ(r1->summary_metrics["pk_mission"].get<double>(), 0.75);

    sim_storage::TrialDbRecord t0;
    t0.run_id = run.id; t0.trial_index = 0; t0.trial_seed = 1; t0.damage_level = "L0_NONE";
    ASSERT_TRUE(repo.insert_trial_batch({t0}));
    // Duplicate (run_id, trial_index) must fail cleanly without throwing
    EXPECT_FALSE(repo.insert_trial_batch({t0}));
    EXPECT_EQ(repo.list_trials(run.id, 10, 0).size(), 1u);
}
