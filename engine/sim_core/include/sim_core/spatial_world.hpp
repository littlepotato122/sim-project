#pragma once

#include "sim_core/coordinates.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace sim_core {

struct RayHit {
    bool hit{false};
    double distance_m{0.0};
    Vec3 point{Vec3::Zero()};
    Vec3 normal{Vec3::UnitZ()};
    RayMedium medium{RayMedium::SKY};
    LandCover land_cover{LandCover::OPEN_PLAIN};
    std::string object_id;
};

struct BackgroundInfo {
    RayMedium medium{RayMedium::SKY};
    LandCover land_cover{LandCover::OPEN_PLAIN};
    double background_dist_m{0.0};
    double clutter_level{0.0};  // 0.0 (clear sky) .. 1.0 (dense clutter)
};

struct BuildingFootprint {
    std::string id;
    std::vector<Eigen::Vector2d> polygon_enu;  // Counter-clockwise 2D vertices in ENU
    double base_z{0.0};
    double roof_z{20.0};
};

struct DemGrid {
    double origin_x{0.0};
    double origin_y{0.0};
    double cell_size_m{10.0};
    int nx{0};
    int ny{0};
    std::vector<float> heights_m;
    std::vector<LandCover> land_cover;

    bool empty() const { return nx < 2 || ny < 2 || heights_m.size() != static_cast<size_t>(nx * ny); }
    double max_x() const { return origin_x + (nx - 1) * cell_size_m; }
    double max_y() const { return origin_y + (ny - 1) * cell_size_m; }

    double height_at(double x, double y) const;
    LandCover land_cover_at(double x, double y) const;
    Vec3 normal_at(double x, double y) const;
};

struct Triangle {
    Vec3 v0{Vec3::Zero()};
    Vec3 v1{Vec3::Zero()};
    Vec3 v2{Vec3::Zero()};
    Vec3 normal{Vec3::UnitZ()};
    std::string object_id;
    Aabb bounds;
};

class BuildingBvh {
public:
    void build(const std::vector<BuildingFootprint>& buildings);
    bool empty() const { return triangles_.empty(); }
    size_t triangle_count() const { return triangles_.size(); }
    RayHit raycast(const Vec3& origin, const Vec3& dir, double max_dist) const;

private:
    struct Node {
        Aabb bounds;
        int left{-1};
        int right{-1};
        int start{0};
        int count{0};
    };

    int build_recursive(int start, int count);
    void raycast_node(int node_idx, const Vec3& origin, const Vec3& dir,
                      const Vec3& inv_dir, double& best_t, RayHit& best_hit) const;

    std::vector<Triangle> triangles_;
    std::vector<int> indices_;
    std::vector<Node> nodes_;
};

class ISpatialWorld {
public:
    virtual ~ISpatialWorld() = default;
    virtual const CoordinateFrame& coord_frame() const = 0;
    virtual double height_at(double x, double y) const = 0;
    virtual LandCover land_cover_at(double x, double y) const = 0;
    virtual RayHit raycast(const Vec3& origin, const Vec3& dir, double max_dist) const = 0;
    virtual bool has_line_of_sight(const Vec3& a, const Vec3& b) const = 0;
    virtual BackgroundInfo query_background(const Vec3& sensor_pos,
                                            const Vec3& target_pos,
                                            double max_range = 5000.0) const = 0;
    virtual const std::vector<BuildingFootprint>& buildings() const = 0;
};

class SpatialWorld : public ISpatialWorld {
public:
    explicit SpatialWorld(const LlaCoord& origin_lla = LlaCoord{30.0, 104.0, 0.0});

    void set_coord_frame(const LlaCoord& origin_lla);
    void set_dem(DemGrid dem);
    void set_buildings(const std::vector<BuildingFootprint>& buildings);

    // Load from JSON map metadata (+ optional binary float32 heights & uint8 land_cover)
    static SpatialWorld load_from_json(const nlohmann::json& map_meta,
                                       const std::string& base_dir = "");
    // Build a flat world with optional buildings (convenient for unit tests)
    static SpatialWorld make_flat(const LlaCoord& origin_lla,
                                  double base_alt_m = 0.0,
                                  LandCover lc = LandCover::OPEN_PLAIN,
                                  const std::vector<BuildingFootprint>& buildings = {});

    const CoordinateFrame& coord_frame() const override { return frame_; }
    const DemGrid& dem() const { return dem_; }
    const std::vector<BuildingFootprint>& buildings() const override { return buildings_; }
    size_t building_triangle_count() const { return bvh_.triangle_count(); }

    double height_at(double x, double y) const override;
    LandCover land_cover_at(double x, double y) const override;
    RayHit raycast(const Vec3& origin, const Vec3& dir, double max_dist) const override;
    bool has_line_of_sight(const Vec3& a, const Vec3& b) const override;
    BackgroundInfo query_background(const Vec3& sensor_pos,
                                    const Vec3& target_pos,
                                    double max_range = 5000.0) const override;

private:
    RayHit raycast_dem(const Vec3& origin, const Vec3& dir, double max_dist) const;

    CoordinateFrame frame_;
    DemGrid dem_;
    std::vector<BuildingFootprint> buildings_;
    BuildingBvh bvh_;
};

}  // namespace sim_core
