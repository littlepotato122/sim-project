#include "sim_core/coordinates.hpp"
#include "sim_core/spatial_world.hpp"

#include <gtest/gtest.h>
#include <cmath>

using namespace sim_core;

TEST(CoordinatesTest, LlaEcefEnuRoundTripSubMillimeter) {
    LlaCoord origin{31.205, 103.582, 800.0};
    CoordinateFrame frame(origin);

    const std::vector<Vec3> pts = {
        Vec3(0.0, 0.0, 0.0),
        Vec3(1234.567, -890.123, 345.6),
        Vec3(-4500.0, 3200.5, 1200.0)
    };
    for (const auto& enu : pts) {
        const LlaCoord lla = frame.enu_to_lla(enu);
        const Vec3 recovered = frame.lla_to_enu(lla);
        EXPECT_NEAR((recovered - enu).norm(), 0.0, 1e-4);
    }
}

TEST(CoordinatesTest, HeadingPitchRollQuaternionRoundTrip) {
    const std::vector<HprDeg> samples = {
        {0.0, 0.0, 0.0},
        {90.0, 0.0, 0.0},
        {180.0, 12.0, -8.0},
        {315.5, -18.0, 15.0}
    };
    for (const auto& hpr : samples) {
        const Quat q = CoordinateFrame::hpr_deg_to_quat(hpr);
        EXPECT_NEAR(q.norm(), 1.0, 1e-9);
        const HprDeg back = CoordinateFrame::quat_to_hpr_deg(q);
        double dh = std::fmod(std::abs(back.heading_deg - hpr.heading_deg), 360.0);
        if (dh > 180.0) dh = 360.0 - dh;
        EXPECT_NEAR(dh, 0.0, 1e-4);
        EXPECT_NEAR(back.pitch_deg, hpr.pitch_deg, 1e-4);
        EXPECT_NEAR(back.roll_deg, hpr.roll_deg, 1e-4);
    }
    // Check heading=0 points North (+Y) and heading=90 points East (+X)
    const Vec3 fwd_north = CoordinateFrame::hpr_deg_to_quat({0.0, 0.0, 0.0}) * Vec3::UnitX();
    EXPECT_NEAR(fwd_north.x(), 0.0, 1e-9);
    EXPECT_NEAR(fwd_north.y(), 1.0, 1e-9);
    const Vec3 fwd_east = CoordinateFrame::hpr_deg_to_quat({90.0, 0.0, 0.0}) * Vec3::UnitX();
    EXPECT_NEAR(fwd_east.x(), 1.0, 1e-9);
    EXPECT_NEAR(fwd_east.y(), 0.0, 1e-9);
}

TEST(SpatialWorldTest, DemAndBuildingBvhOcclusionAndPriority) {
    BuildingFootprint bldg;
    bldg.id = "office_a";
    bldg.base_z = 50.0;
    bldg.roof_z = 90.0;
    bldg.polygon_enu = {{90.0, -20.0}, {110.0, -20.0}, {110.0, 20.0}, {90.0, 20.0}};
    SpatialWorld world = SpatialWorld::make_flat({30.658, 104.065, 0.0}, 50.0, LandCover::URBAN, {bldg});

    // Ray through building hits BUILDING at x=90
    RayHit hit = world.raycast(Vec3(0.0, 0.0, 70.0), Vec3(1.0, 0.0, 0.0), 300.0);
    ASSERT_TRUE(hit.hit);
    EXPECT_EQ(hit.medium, RayMedium::BUILDING);
    EXPECT_EQ(hit.object_id, "office_a");
    EXPECT_NEAR(hit.distance_m, 90.0, 0.05);
    EXPECT_FALSE(world.has_line_of_sight(Vec3(0.0, 0.0, 70.0), Vec3(200.0, 0.0, 70.0)));

    // Ray above roof clears building
    EXPECT_TRUE(world.has_line_of_sight(Vec3(0.0, 0.0, 100.0), Vec3(200.0, 0.0, 100.0)));
}

TEST(SpatialWorldTest, BackgroundRaycastDistinguishesSkyVsMountain) {
    SpatialWorld world({31.205, 103.582, 0.0});
    DemGrid dem;
    dem.origin_x = -500.0; dem.origin_y = -500.0; dem.cell_size_m = 20.0;
    dem.nx = 51; dem.ny = 51;
    dem.heights_m.resize(dem.nx * dem.ny);
    dem.land_cover.assign(dem.nx * dem.ny, LandCover::MOUNTAIN_FOREST);
    for (int iy = 0; iy < dem.ny; ++iy) {
        for (int ix = 0; ix < dem.nx; ++ix) {
            const double x = dem.origin_x + ix * dem.cell_size_m;
            // Steep ridge on the East (+X > 150)
            const double h = (x > 150.0) ? std::min(300.0, (x - 150.0) * 1.2) : 0.0;
            dem.heights_m[iy * dem.nx + ix] = static_cast<float>(h);
        }
    }
    world.set_dem(std::move(dem));

    // Looking slightly upward above ridge -> SKY
    const auto bg_sky = world.query_background(Vec3(0.0, 0.0, 5.0), Vec3(100.0, 0.0, 140.0), 1000.0);
    EXPECT_EQ(bg_sky.medium, RayMedium::SKY);
    EXPECT_LT(bg_sky.clutter_level, 0.15);

    // Looking horizontally into mountain ridge -> TERRAIN (MOUNTAIN_FOREST)
    const auto bg_mtn = world.query_background(Vec3(0.0, 0.0, 50.0), Vec3(100.0, 0.0, 50.0), 1000.0);
    EXPECT_EQ(bg_mtn.medium, RayMedium::TERRAIN);
    EXPECT_EQ(bg_mtn.land_cover, LandCover::MOUNTAIN_FOREST);
    EXPECT_GT(bg_mtn.clutter_level, 0.7);
}
