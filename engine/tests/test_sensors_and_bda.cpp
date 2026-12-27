#include "cuas/cuas_plugin.hpp"
#include "sim_core/sim_engine.hpp"

#include <gtest/gtest.h>

using namespace sim_core;

TEST(SensorsTest, EoIrMountainBackgroundDegradesJitterAndIdComparedToSky) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);

    SpatialWorld world({31.205, 103.582, 0.0});
    DemGrid dem;
    dem.origin_x = -600.0; dem.origin_y = -600.0; dem.cell_size_m = 20.0;
    dem.nx = 61; dem.ny = 61;
    dem.heights_m.resize(dem.nx * dem.ny);
    dem.land_cover.assign(dem.nx * dem.ny, LandCover::MOUNTAIN_FOREST);
    for (int iy = 0; iy < dem.ny; ++iy) {
        for (int ix = 0; ix < dem.nx; ++ix) {
            const double x = dem.origin_x + ix * dem.cell_size_m;
            dem.heights_m[iy * dem.nx + ix] = static_cast<float>(x > 280.0 ? std::min(350.0, (x - 280.0) * 1.4) : 0.0);
        }
    }
    world.set_dem(std::move(dem));

    auto run_eoir_jitter = [&](double uav_z) -> std::pair<RayMedium, double> {
        EntityManager em;
        auto& def = em.create_entity("def", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 3.0);
        def.sensors.push_back(reg.create_sensor("eoir_tracker", {{"scan_interval_s", 0.05}, {"track_lock_confirm_s", 0.05}}));
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(240.0, 0.0, uav_z);
        uav.visual_size_m = 0.6;
        uav.thermal_contrast_k = 14.0;
        em.capture_snapshots();

        DeterministicRng rng(99);
        EventBus ev;
        std::vector<TrackState> tracks;
        std::vector<VisualPrimitive> vis;
        for (int i = 0; i < 6; ++i) {
            def.sensors[0]->step(def, i * 60'000, 60'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        EXPECT_FALSE(tracks.empty());
        return {tracks.front().background_medium, tracks.front().ang_jitter_rad};
    };

    auto [med_sky, jitter_sky] = run_eoir_jitter(160.0);   // Looking steeply upward into clear sky
    auto [med_mtn, jitter_mtn] = run_eoir_jitter(60.0);    // Backing into eastern mountain ridge

    EXPECT_EQ(med_sky, RayMedium::SKY);
    EXPECT_EQ(med_mtn, RayMedium::TERRAIN);
    EXPECT_GT(jitter_mtn, jitter_sky * 2.5);
}

TEST(SensorsTest, RadarDetectsStrongerAtCloserRangeAndTracksMovingConvoy) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = SpatialWorld::make_flat({30.0, 104.0, 0.0}, 0.0, LandCover::OPEN_PLAIN);

    auto measure_snr = [&](double dist_m, const Vec3& def_vel, const Vec3& uav_vel) -> double {
        EntityManager em;
        auto& def = em.create_entity("truck", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 3.0);
        def.transform.vel = def_vel;
        def.sensors.push_back(reg.create_sensor("radar_eq", {{"tx_power_w", 120.0}, {"scan_interval_s", 0.1}, {"m_confirm", 1}}));
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(dist_m, 0.0, 80.0);
        uav.transform.vel = uav_vel;
        uav.rcs_m2 = 0.04;
        em.capture_snapshots();

        DeterministicRng rng(123);
        EventBus ev;
        std::vector<TrackState> tracks;
        std::vector<VisualPrimitive> vis;
        for (int i = 0; i < 6; ++i) {
            def.sensors[0]->step(def, i * 150'000, 150'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        return tracks.empty() ? -100.0 : tracks.front().snr_db;
    };

    const double snr_near = measure_snr(400.0, Vec3(10.0, 0.0, 0.0), Vec3(-15.0, 0.0, 0.0));
    const double snr_far = measure_snr(800.0, Vec3(10.0, 0.0, 0.0), Vec3(-15.0, 0.0, 0.0));
    EXPECT_GT(snr_near, -50.0);
    EXPECT_GT(snr_far, -50.0);
    // R doubled -> ~12 dB drop in 1/R^4 radar equation
    EXPECT_NEAR(snr_near - snr_far, 12.04, 1.5);
}

TEST(BdaAndRoeTest, RuleBasedAssignerCeasesFireOnObservedNeutralizedBda) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto dm = reg.create_decision_maker("rule_based_roe", nlohmann::json::object());
    ASSERT_NE(dm, nullptr);

    DecisionContext ctx;
    ctx.defender_pos_enu = Vec3::Zero();
    ctx.roe.use_observed_bda = true;
    ctx.roe.weapon_priority = {"rf_jammer", "micro_missile"};

    TrackState tr;
    tr.track_id = 101;
    tr.associated_entity_id = 2;
    tr.confirmed = true;
    tr.locked = true;
    tr.pos_enu = Vec3(400.0, 0.0, 50.0);
    tr.observed_bda = ObservedBdaState::ALIVE;

    EffectorStatus eff;
    eff.effector_id = "msl_1";
    eff.effector_type = "micro_missile";
    eff.min_range_m = 100.0;
    eff.max_range_m = 2000.0;
    eff.ammo_remaining = 4;
    eff.ready = true;
    ctx.effectors.push_back(eff);
    ctx.perceived_tracks.push_back(tr);

    auto o1 = dm->decide(ctx);
    ASSERT_EQ(o1.size(), 1u);
    EXPECT_EQ(o1[0].action, EngagementOrder::Action::ENGAGE);

    // Once sensor reports CONFIRMED_NEUTRALIZED, ROE must issue CEASE_FIRE
    ctx.perceived_tracks[0].observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
    auto o2 = dm->decide(ctx);
    ASSERT_EQ(o2.size(), 1u);
    EXPECT_EQ(o2[0].action, EngagementOrder::Action::CEASE_FIRE);
}

TEST(SensorsTest, RadarContinuousDopplerNotchHasNoJump) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    SpatialWorld world({31.205, 103.582, 0.0});
    DemGrid dem;
    dem.origin_x = -600.0; dem.origin_y = -600.0; dem.cell_size_m = 20.0;
    dem.nx = 61; dem.ny = 61;
    dem.heights_m.resize(dem.nx * dem.ny);
    dem.land_cover.assign(dem.nx * dem.ny, LandCover::MOUNTAIN_FOREST);
    for (int iy = 0; iy < dem.ny; ++iy) {
        for (int ix = 0; ix < dem.nx; ++ix) {
            const double x = dem.origin_x + ix * dem.cell_size_m;
            dem.heights_m[iy * dem.nx + ix] = static_cast<float>(x > 360.0 ? std::min(400.0, (x - 360.0) * 1.6) : 0.0);
        }
    }
    world.set_dem(std::move(dem));

    auto measure_snr_at_v = [&](double vr) -> double {
        EntityManager em;
        auto& def = em.create_entity("rad_plat", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 3.0);
        def.sensors.push_back(reg.create_sensor("radar_eq", {
            {"tx_power_w", 200.0}, {"scan_interval_s", 0.05}, {"m_confirm", 1},
            {"doppler_notch_mps", 1.8}, {"mti_improvement_db", 28.0}, {"pfa", 0.99}
        }));
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(300.0, 0.0, 50.0);
        uav.transform.vel = Vec3(-vr, 0.0, 0.0);
        uav.rcs_m2 = 0.04;
        em.capture_snapshots();

        DeterministicRng rng(55);
        EventBus ev;
        std::vector<TrackState> tracks;
        std::vector<VisualPrimitive> vis;
        for (int i = 0; i < 4; ++i) {
            def.sensors[0]->step(def, i * 60'000, 60'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        return tracks.empty() ? -100.0 : tracks.back().snr_db;
    };

    const double snr_low = measure_snr_at_v(0.5);
    const double snr_below = measure_snr_at_v(1.7);
    const double snr_above = measure_snr_at_v(1.9);
    const double snr_fast = measure_snr_at_v(4.0);
    EXPECT_GT(snr_below, -90.0);
    EXPECT_GT(snr_above, -90.0);
    EXPECT_GT(snr_fast, snr_low + 8.0);
    // Smooth Gaussian MTI notch avoids the old ~13 dB discontinuity across v_notch=1.8 m/s
    EXPECT_NEAR(snr_above - snr_below, 2.0, 2.5);
}

TEST(SensorsTest, EoIrTracksMultipleTargetsIndependentlyWithOcclusionReset) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);

    BuildingFootprint bldg;
    bldg.id = "wall";
    bldg.base_z = 0.0;
    bldg.roof_z = 80.0;
    bldg.polygon_enu = {{90.0, 10.0}, {110.0, 10.0}, {110.0, 90.0}, {90.0, 90.0}};
    auto world = SpatialWorld::make_flat({30.6, 104.0, 0.0}, 0.0, LandCover::OPEN_PLAIN, {bldg});

    EntityManager em;
    auto& def = em.create_entity("def", "platform", "blue");
    def.transform.pos = Vec3(0.0, 0.0, 5.0);
    def.sensors.push_back(reg.create_sensor("eoir_tracker", {
        {"scan_interval_s", 0.05}, {"track_lock_confirm_s", 0.25}, {"max_range_m", 2500.0}
    }));
    auto& uav_clear = em.create_entity("uav_clear", "uav", "red");
    uav_clear.transform.pos = Vec3(220.0, -50.0, 120.0);
    uav_clear.visual_size_m = 0.8; uav_clear.thermal_contrast_k = 18.0;
    auto& uav_blocked = em.create_entity("uav_blocked", "uav", "red");
    uav_blocked.transform.pos = Vec3(220.0, 50.0, 20.0);  // Behind wall y=[10,90], roof=80
    uav_blocked.visual_size_m = 0.8; uav_blocked.thermal_contrast_k = 18.0;
    em.capture_snapshots();

    DeterministicRng rng(19);
    EventBus ev;
    std::vector<TrackState> tracks;
    std::vector<VisualPrimitive> vis;
    // Step only 0.15s (< 0.25s lock confirm) -> neither locked yet
    for (int i = 0; i < 4; ++i) {
        def.sensors[0]->step(def, i * 50'000, 50'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
    }
    bool clear_locked_early = false;
    for (const auto& t : tracks) {
        if (t.associated_entity_id == uav_clear.id) clear_locked_early = t.locked;
    }
    EXPECT_FALSE(clear_locked_early);

    // Step through 0.45s -> clear target locks independently; blocked target stays absent/unlocked
    for (int i = 4; i < 10; ++i) {
        def.sensors[0]->step(def, i * 50'000, 50'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
    }
    bool clear_locked = false;
    bool blocked_locked = false;
    for (const auto& t : tracks) {
        if (t.associated_entity_id == uav_clear.id) clear_locked = t.locked;
        if (t.associated_entity_id == uav_blocked.id) blocked_locked = t.locked;
    }
    EXPECT_TRUE(clear_locked);
    EXPECT_FALSE(blocked_locked);
}

TEST(BdaAndRoeTest, RadarBdaRejectsHealthyHoverAndConfirmsPostCruiseHoverAndFall) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto world = SpatialWorld::make_flat({30.0, 104.0, 0.0}, 0.0, LandCover::OPEN_PLAIN);

    // Case 1: healthy UAV hovering gently throughout -> MUST remain ALIVE
    {
        EntityManager em;
        auto& def = em.create_entity("def", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 3.0);
        def.sensors.push_back(reg.create_sensor("radar_eq", {{"tx_power_w", 200.0}, {"scan_interval_s", 0.1}, {"m_confirm", 2}}));
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(300.0, 0.0, 80.0);
        uav.transform.vel = Vec3(0.0, 0.0, 0.0);
        uav.rcs_m2 = 0.05;
        em.capture_snapshots();

        DeterministicRng rng(7);
        EventBus ev; std::vector<TrackState> tracks; std::vector<VisualPrimitive> vis;
        for (int i = 0; i < 30; ++i) {
            def.sensors[0]->step(def, i * 110'000, 110'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        ASSERT_FALSE(tracks.empty());
        EXPECT_EQ(tracks.front().observed_bda, ObservedBdaState::ALIVE);
    }

    // Case 2: UAV cruises at 18 m/s then drops into hover (RF soft-kill) -> latches CONFIRMED_NEUTRALIZED
    {
        EntityManager em;
        auto& def = em.create_entity("def", "platform", "blue");
        def.transform.pos = Vec3(0.0, 0.0, 3.0);
        def.sensors.push_back(reg.create_sensor("radar_eq", {{"tx_power_w", 200.0}, {"scan_interval_s", 0.1}, {"m_confirm", 2}}));
        auto& uav = em.create_entity("uav", "uav", "red");
        uav.transform.pos = Vec3(400.0, 0.0, 80.0);
        uav.transform.vel = Vec3(-18.0, 0.0, 0.0);
        uav.rcs_m2 = 0.05;

        DeterministicRng rng(11);
        EventBus ev; std::vector<TrackState> tracks; std::vector<VisualPrimitive> vis;
        for (int i = 0; i < 18; ++i) {
            uav.transform.pos += uav.transform.vel * 0.11;
            em.capture_snapshots();
            def.sensors[0]->step(def, i * 110'000, 110'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        uav.transform.vel = Vec3::Zero();
        for (int i = 18; i < 70; ++i) {
            em.capture_snapshots();
            def.sensors[0]->step(def, i * 110'000, 110'000, world, EnvironmentState{}, em, rng, tracks, ev, vis);
        }
        ASSERT_FALSE(tracks.empty());
        EXPECT_EQ(tracks.front().observed_bda, ObservedBdaState::CONFIRMED_NEUTRALIZED)
            << "vel=" << tracks.front().vel_enu.transpose() << " reason=" << tracks.front().bda_reason;
    }
}

TEST(BdaAndRoeTest, AssignerEnforcesSalvoLimitCooldownAndNeutralizedPrecedence) {
    PluginRegistry reg;
    cuas::register_cuas_plugin(reg);
    auto dm = reg.create_decision_maker("rule_based_roe", nlohmann::json::object());
    ASSERT_NE(dm, nullptr);

    DecisionContext ctx;
    ctx.sim_time_us = 1'000'000;
    ctx.defender_pos_enu = Vec3::Zero();
    ctx.roe.use_observed_bda = true;
    ctx.roe.max_salvo_per_target = 1;
    ctx.roe.reengage_cooldown_s = 2.0;
    ctx.roe.weapon_priority = {"micro_missile"};

    EffectorStatus eff;
    eff.effector_id = "msl_1";
    eff.effector_type = "micro_missile";
    eff.min_range_m = 50.0;
    eff.max_range_m = 2000.0;
    eff.ammo_remaining = 4;
    eff.ready = true;
    ctx.effectors.push_back(eff);

    TrackState t_rad;
    t_rad.track_id = 10; t_rad.associated_entity_id = 5; t_rad.confirmed = true; t_rad.locked = true;
    t_rad.pos_enu = Vec3(400.0, 0.0, 50.0); t_rad.observed_bda = ObservedBdaState::ALIVE;
    ctx.perceived_tracks = {t_rad};

    auto o1 = dm->decide(ctx);
    ASSERT_EQ(o1.size(), 1u);
    EXPECT_EQ(o1[0].action, EngagementOrder::Action::ENGAGE);

    // Notify missile launch -> hits max_salvo_per_target=1 -> should HOLD_FIRE
    dm->notify_engagement_event(10, "msl_1", ctx.sim_time_us, "LAUNCH");
    ctx.sim_time_us = 1'500'000;
    auto o2 = dm->decide(ctx);
    ASSERT_EQ(o2.size(), 1u);
    EXPECT_EQ(o2[0].action, EngagementOrder::Action::HOLD_FIRE);

    // Even if radar track says ALIVE, EO track reporting CONFIRMED_NEUTRALIZED for entity 5 forces CEASE_FIRE
    TrackState t_eo = t_rad;
    t_eo.track_id = 11;
    t_eo.observed_bda = ObservedBdaState::CONFIRMED_NEUTRALIZED;
    ctx.roe.max_salvo_per_target = 4;
    ctx.sim_time_us = 5'000'000;
    ctx.perceived_tracks = {t_rad, t_eo};
    auto o3 = dm->decide(ctx);
    ASSERT_FALSE(o3.empty());
    bool saw_ceasefire = false;
    bool saw_engage = false;
    for (const auto& o : o3) {
        if (o.action == EngagementOrder::Action::CEASE_FIRE) saw_ceasefire = true;
        if (o.action == EngagementOrder::Action::ENGAGE) saw_engage = true;
    }
    EXPECT_TRUE(saw_ceasefire);
    EXPECT_FALSE(saw_engage);
}
