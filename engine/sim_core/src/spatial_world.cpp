#include "sim_core/spatial_world.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace sim_core {

namespace {

Aabb merge_aabb(const Aabb& a, const Aabb& b) {
    return Aabb{a.min.cwiseMin(b.min), a.max.cwiseMax(b.max)};
}

bool intersect_aabb(const Aabb& box, const Vec3& origin, const Vec3& inv_dir, double max_t) {
    double tmin = 0.0;
    double tmax = max_t;
    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(inv_dir[axis]) > 1e20) {
            if (origin[axis] < box.min[axis] || origin[axis] > box.max[axis]) return false;
            continue;
        }
        double t1 = (box.min[axis] - origin[axis]) * inv_dir[axis];
        double t2 = (box.max[axis] - origin[axis]) * inv_dir[axis];
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) return false;
    }
    return true;
}

bool intersect_triangle(const Triangle& tri,
                        const Vec3& origin,
                        const Vec3& dir,
                        double max_t,
                        double& out_t) {
    constexpr double kEps = 1e-8;
    const Vec3 e1 = tri.v1 - tri.v0;
    const Vec3 e2 = tri.v2 - tri.v0;
    const Vec3 pvec = dir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) < kEps) return false;

    const double inv_det = 1.0 / det;
    const Vec3 tvec = origin - tri.v0;
    const double u = tvec.dot(pvec) * inv_det;
    if (u < -1e-6 || u > 1.0 + 1e-6) return false;

    const Vec3 qvec = tvec.cross(e1);
    const double v = dir.dot(qvec) * inv_det;
    if (v < -1e-6 || u + v > 1.0 + 1e-6) return false;

    const double t = e2.dot(qvec) * inv_det;
    if (t < 1e-4 || t > max_t) return false;
    out_t = t;
    return true;
}

void push_tri(std::vector<Triangle>& out, const Vec3& a, const Vec3& b, const Vec3& c,
              const std::string& id) {
    Vec3 n = (b - a).cross(c - a);
    const double len = n.norm();
    if (len < 1e-9) return;
    n /= len;
    Aabb box;
    box.min = a.cwiseMin(b).cwiseMin(c);
    box.max = a.cwiseMax(b).cwiseMax(c);
    out.push_back(Triangle{a, b, c, n, id, box});
}

double clutter_from_land_cover(LandCover lc) {
    switch (lc) {
        case LandCover::OPEN_PLAIN: return 0.25;
        case LandCover::RUNWAY: return 0.15;
        case LandCover::WATER_SEA: return 0.35;
        case LandCover::MOUNTAIN_FOREST: return 0.85;
        case LandCover::URBAN: return 0.90;
    }
    return 0.25;
}

}  // namespace

double DemGrid::height_at(double x, double y) const {
    if (empty()) return 0.0;
    const double fx = std::clamp((x - origin_x) / cell_size_m, 0.0, static_cast<double>(nx - 1));
    const double fy = std::clamp((y - origin_y) / cell_size_m, 0.0, static_cast<double>(ny - 1));
    const int ix = std::min(static_cast<int>(fx), nx - 2);
    const int iy = std::min(static_cast<int>(fy), ny - 2);
    const double tx = fx - ix;
    const double ty = fy - iy;

    const double h00 = heights_m[static_cast<size_t>(iy * nx + ix)];
    const double h10 = heights_m[static_cast<size_t>(iy * nx + ix + 1)];
    const double h01 = heights_m[static_cast<size_t>((iy + 1) * nx + ix)];
    const double h11 = heights_m[static_cast<size_t>((iy + 1) * nx + ix + 1)];

    const double hx0 = h00 * (1.0 - tx) + h10 * tx;
    const double hx1 = h01 * (1.0 - tx) + h11 * tx;
    return hx0 * (1.0 - ty) + hx1 * ty;
}

LandCover DemGrid::land_cover_at(double x, double y) const {
    if (empty() || land_cover.size() != static_cast<size_t>(nx * ny)) {
        return LandCover::OPEN_PLAIN;
    }
    const int ix = std::clamp(static_cast<int>(std::llround((x - origin_x) / cell_size_m)), 0, nx - 1);
    const int iy = std::clamp(static_cast<int>(std::llround((y - origin_y) / cell_size_m)), 0, ny - 1);
    return land_cover[static_cast<size_t>(iy * nx + ix)];
}

Vec3 DemGrid::normal_at(double x, double y) const {
    const double eps = std::max(0.5, cell_size_m * 0.25);
    const double hx1 = height_at(x + eps, y);
    const double hx0 = height_at(x - eps, y);
    const double hy1 = height_at(x, y + eps);
    const double hy0 = height_at(x, y - eps);
    Vec3 n(-(hx1 - hx0) / (2.0 * eps), -(hy1 - hy0) / (2.0 * eps), 1.0);
    n.normalize();
    return n;
}

void BuildingBvh::build(const std::vector<BuildingFootprint>& buildings) {
    triangles_.clear();
    indices_.clear();
    nodes_.clear();

    for (const auto& b : buildings) {
        if (b.polygon_enu.size() < 3 || b.roof_z <= b.base_z) continue;
        const size_t n = b.polygon_enu.size();

        // Walls (both sides implicitly handled via abs(det) in Möller–Trumbore)
        for (size_t i = 0; i < n; ++i) {
            const auto& p0 = b.polygon_enu[i];
            const auto& p1 = b.polygon_enu[(i + 1) % n];
            const Vec3 b0(p0.x(), p0.y(), b.base_z);
            const Vec3 b1(p1.x(), p1.y(), b.base_z);
            const Vec3 t0(p0.x(), p0.y(), b.roof_z);
            const Vec3 t1(p1.x(), p1.y(), b.roof_z);
            push_tri(triangles_, b0, b1, t1, b.id);
            push_tri(triangles_, b0, t1, t0, b.id);
        }

        // Roof fan triangulation (convex/star polygons)
        const Vec3 r0(b.polygon_enu[0].x(), b.polygon_enu[0].y(), b.roof_z);
        for (size_t i = 1; i + 1 < n; ++i) {
            const Vec3 r1(b.polygon_enu[i].x(), b.polygon_enu[i].y(), b.roof_z);
            const Vec3 r2(b.polygon_enu[i + 1].x(), b.polygon_enu[i + 1].y(), b.roof_z);
            push_tri(triangles_, r0, r1, r2, b.id);
        }
    }

    if (triangles_.empty()) return;

    indices_.resize(triangles_.size());
    std::iota(indices_.begin(), indices_.end(), 0);
    nodes_.reserve(triangles_.size() * 2);
    build_recursive(0, static_cast<int>(triangles_.size()));
}

int BuildingBvh::build_recursive(int start, int count) {
    const int node_idx = static_cast<int>(nodes_.size());
    nodes_.push_back(Node{});

    Aabb box = triangles_[indices_[start]].bounds;
    for (int i = 1; i < count; ++i) {
        box = merge_aabb(box, triangles_[indices_[start + i]].bounds);
    }
    nodes_[node_idx].bounds = box;

    if (count <= 4) {
        nodes_[node_idx].start = start;
        nodes_[node_idx].count = count;
        return node_idx;
    }

    const Vec3 ext = box.max - box.min;
    int axis = 0;
    if (ext.y() > ext.x() && ext.y() >= ext.z()) axis = 1;
    else if (ext.z() > ext.x() && ext.z() > ext.y()) axis = 2;

    const int mid = count / 2;
    std::nth_element(
        indices_.begin() + start,
        indices_.begin() + start + mid,
        indices_.begin() + start + count,
        [this, axis](int a, int b) {
            const double ca = 0.5 * (triangles_[a].bounds.min[axis] + triangles_[a].bounds.max[axis]);
            const double cb = 0.5 * (triangles_[b].bounds.min[axis] + triangles_[b].bounds.max[axis]);
            return ca < cb;
        });

    const int left = build_recursive(start, mid);
    const int right = build_recursive(start + mid, count - mid);
    nodes_[node_idx].left = left;
    nodes_[node_idx].right = right;
    nodes_[node_idx].count = 0;
    return node_idx;
}

RayHit BuildingBvh::raycast(const Vec3& origin, const Vec3& dir, double max_dist) const {
    RayHit best;
    if (nodes_.empty() || max_dist <= 0.0) return best;

    Vec3 inv_dir;
    for (int i = 0; i < 3; ++i) {
        inv_dir[i] = (std::abs(dir[i]) > 1e-12) ? (1.0 / dir[i]) : 1e30;
    }

    double best_t = max_dist;
    raycast_node(0, origin, dir, inv_dir, best_t, best);
    return best;
}

void BuildingBvh::raycast_node(int node_idx, const Vec3& origin, const Vec3& dir,
                               const Vec3& inv_dir, double& best_t, RayHit& best_hit) const {
    const Node& node = nodes_[node_idx];
    if (!intersect_aabb(node.bounds, origin, inv_dir, best_t)) return;

    if (node.count > 0) {
        for (int i = 0; i < node.count; ++i) {
            const Triangle& tri = triangles_[indices_[node.start + i]];
            double t = 0.0;
            if (intersect_triangle(tri, origin, dir, best_t, t) && t < best_t) {
                best_t = t;
                best_hit.hit = true;
                best_hit.distance_m = t;
                best_hit.point = origin + dir * t;
                best_hit.normal = (tri.normal.dot(dir) < 0.0) ? tri.normal : -tri.normal;
                best_hit.medium = RayMedium::BUILDING;
                best_hit.land_cover = LandCover::URBAN;
                best_hit.object_id = tri.object_id;
            }
        }
        return;
    }

    if (node.left >= 0) raycast_node(node.left, origin, dir, inv_dir, best_t, best_hit);
    if (node.right >= 0) raycast_node(node.right, origin, dir, inv_dir, best_t, best_hit);
}

SpatialWorld::SpatialWorld(const LlaCoord& origin_lla) : frame_(origin_lla) {}

void SpatialWorld::set_coord_frame(const LlaCoord& origin_lla) {
    frame_ = CoordinateFrame(origin_lla);
}

void SpatialWorld::set_dem(DemGrid dem) {
    dem_ = std::move(dem);
}

void SpatialWorld::set_buildings(const std::vector<BuildingFootprint>& buildings) {
    buildings_ = buildings;
    bvh_.build(buildings_);
}

SpatialWorld SpatialWorld::make_flat(const LlaCoord& origin_lla,
                                     double base_alt_m,
                                     LandCover lc,
                                     const std::vector<BuildingFootprint>& buildings) {
    SpatialWorld world(origin_lla);
    DemGrid dem;
    dem.origin_x = -2000.0;
    dem.origin_y = -2000.0;
    dem.cell_size_m = 50.0;
    dem.nx = 81;
    dem.ny = 81;
    dem.heights_m.assign(static_cast<size_t>(dem.nx * dem.ny), static_cast<float>(base_alt_m));
    dem.land_cover.assign(static_cast<size_t>(dem.nx * dem.ny), lc);
    world.set_dem(std::move(dem));
    if (!buildings.empty()) world.set_buildings(buildings);
    return world;
}

SpatialWorld SpatialWorld::load_from_json(const nlohmann::json& map_meta,
                                          const std::string& base_dir) {
    LlaCoord origin{30.0, 104.0, 0.0};
    if (map_meta.contains("origin_lla")) {
        const auto& o = map_meta["origin_lla"];
        origin.lat_deg = o.value("lat_deg", 30.0);
        origin.lon_deg = o.value("lon_deg", 104.0);
        origin.alt_m = o.value("alt_m", 0.0);
    }

    SpatialWorld world(origin);
    namespace fs = std::filesystem;
    const fs::path dir = base_dir.empty() ? fs::path(".") : fs::path(base_dir);

    if (map_meta.contains("dem")) {
        const auto& d = map_meta["dem"];
        DemGrid dem;
        dem.origin_x = d.value("origin_x", 0.0);
        dem.origin_y = d.value("origin_y", 0.0);
        dem.cell_size_m = d.value("cell_size_m", 10.0);
        dem.nx = d.value("nx", 0);
        dem.ny = d.value("ny", 0);
        const size_t total = static_cast<size_t>(std::max(0, dem.nx) * std::max(0, dem.ny));

        if (d.contains("heights_file") && total > 0) {
            const fs::path hf = dir / d["heights_file"].get<std::string>();
            std::ifstream in(hf, std::ios::binary);
            if (!in) throw std::runtime_error("Failed to open DEM heights file: " + hf.string());
            dem.heights_m.resize(total);
            in.read(reinterpret_cast<char*>(dem.heights_m.data()),
                    static_cast<std::streamsize>(total * sizeof(float)));
        } else if (d.contains("heights_m")) {
            dem.heights_m = d["heights_m"].get<std::vector<float>>();
        } else if (total > 0) {
            dem.heights_m.assign(total, d.value("flat_height_m", 0.0f));
        }

        if (d.contains("land_cover_file") && total > 0) {
            const fs::path lf = dir / d["land_cover_file"].get<std::string>();
            std::ifstream in(lf, std::ios::binary);
            if (in) {
                std::vector<uint8_t> raw(total);
                in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(total));
                dem.land_cover.resize(total);
                for (size_t i = 0; i < total; ++i) {
                    dem.land_cover[i] = static_cast<LandCover>(std::min<uint8_t>(raw[i], 4));
                }
            }
        }
        if (dem.land_cover.size() != total && total > 0) {
            const LandCover def_lc = parse_land_cover(d.value("default_land_cover", "OPEN_PLAIN"));
            dem.land_cover.assign(total, def_lc);
        }
        world.set_dem(std::move(dem));
    }

    std::vector<BuildingFootprint> buildings;
    auto parse_buildings = [&buildings](const nlohmann::json& arr) {
        if (!arr.is_array()) return;
        for (const auto& b : arr) {
            BuildingFootprint fp;
            fp.id = b.value("id", "bldg");
            fp.base_z = b.value("base_z", 0.0);
            fp.roof_z = b.value("roof_z", 20.0);
            if (b.contains("polygon_enu") && b["polygon_enu"].is_array()) {
                for (const auto& pt : b["polygon_enu"]) {
                    if (pt.is_array() && pt.size() >= 2) {
                        fp.polygon_enu.emplace_back(pt[0].get<double>(), pt[1].get<double>());
                    }
                }
            }
            if (fp.polygon_enu.size() >= 3) buildings.push_back(std::move(fp));
        }
    };

    if (map_meta.contains("buildings_file")) {
        const fs::path bf = dir / map_meta["buildings_file"].get<std::string>();
        std::ifstream in(bf);
        if (in) {
            nlohmann::json bj;
            in >> bj;
            if (bj.contains("buildings")) parse_buildings(bj["buildings"]);
            else parse_buildings(bj);
        }
    }
    if (map_meta.contains("buildings")) {
        parse_buildings(map_meta["buildings"]);
    }
    if (!buildings.empty()) world.set_buildings(buildings);

    return world;
}

double SpatialWorld::height_at(double x, double y) const {
    return dem_.height_at(x, y);
}

LandCover SpatialWorld::land_cover_at(double x, double y) const {
    return dem_.land_cover_at(x, y);
}

RayHit SpatialWorld::raycast_dem(const Vec3& origin, const Vec3& dir, double max_dist) const {
    RayHit result;
    if (dem_.empty() || max_dist <= 0.0) return result;

    // 2D-grid step marching at half cell size with bisection refinement on sign change.
    const double step_m = std::max(1.0, dem_.cell_size_m * 0.45);
    const int max_steps = static_cast<int>(std::ceil(max_dist / step_m)) + 1;

    double prev_t = 0.0;
    Vec3 prev_p = origin;
    double prev_diff = prev_p.z() - dem_.height_at(prev_p.x(), prev_p.y());

    for (int i = 1; i <= max_steps; ++i) {
        const double t = std::min(max_dist, i * step_m);
        const Vec3 p = origin + dir * t;

        // If outside DEM horizontal extent, stop clamping after exiting bounds cleanly
        const bool inside = (p.x() >= dem_.origin_x && p.x() <= dem_.max_x() &&
                             p.y() >= dem_.origin_y && p.y() <= dem_.max_y());
        if (!inside) {
            if (t >= max_dist) break;
            prev_t = t;
            prev_p = p;
            prev_diff = p.z() - dem_.height_at(p.x(), p.y());
            continue;
        }

        const double diff = p.z() - dem_.height_at(p.x(), p.y());
        if (diff <= 0.0 && prev_diff > 0.0) {
            double lo = prev_t;
            double hi = t;
            for (int iter = 0; iter < 12; ++iter) {
                const double mid = 0.5 * (lo + hi);
                const Vec3 mp = origin + dir * mid;
                if (mp.z() - dem_.height_at(mp.x(), mp.y()) > 0.0) lo = mid;
                else hi = mid;
            }
            const double hit_t = 0.5 * (lo + hi);
            const Vec3 hit_p = origin + dir * hit_t;
            const LandCover lc = dem_.land_cover_at(hit_p.x(), hit_p.y());
            result.hit = true;
            result.distance_m = hit_t;
            result.point = hit_p;
            result.normal = dem_.normal_at(hit_p.x(), hit_p.y());
            result.land_cover = lc;
            result.medium = (lc == LandCover::WATER_SEA) ? RayMedium::WATER : RayMedium::TERRAIN;
            result.object_id = "terrain";
            return result;
        }

        prev_t = t;
        prev_p = p;
        prev_diff = diff;
        if (t >= max_dist) break;
    }
    return result;
}

RayHit SpatialWorld::raycast(const Vec3& origin, const Vec3& dir_in, double max_dist) const {
    if (max_dist <= 0.0 || dir_in.squaredNorm() < 1e-12) return RayHit{};
    const Vec3 dir = dir_in.normalized();

    RayHit b_hit;
    if (!bvh_.empty()) {
        b_hit = bvh_.raycast(origin, dir, max_dist);
    }
    const double dem_max = b_hit.hit ? b_hit.distance_m : max_dist;
    RayHit t_hit = raycast_dem(origin, dir, dem_max);

    if (t_hit.hit && (!b_hit.hit || t_hit.distance_m < b_hit.distance_m)) return t_hit;
    if (b_hit.hit) return b_hit;
    return RayHit{};
}

bool SpatialWorld::has_line_of_sight(const Vec3& a, const Vec3& b) const {
    const Vec3 delta = b - a;
    const double dist = delta.norm();
    if (dist < 1e-3) return true;
    const RayHit hit = raycast(a, delta / dist, dist - 0.15);
    return !hit.hit;
}

BackgroundInfo SpatialWorld::query_background(const Vec3& sensor_pos,
                                              const Vec3& target_pos,
                                              double max_range) const {
    BackgroundInfo info;
    const Vec3 delta = target_pos - sensor_pos;
    const double dist = delta.norm();
    if (dist < 1e-3) return info;

    const Vec3 dir = delta / dist;
    const RayHit hit = raycast(target_pos + dir * 0.5, dir, max_range);
    if (!hit.hit) {
        info.medium = RayMedium::SKY;
        info.land_cover = LandCover::OPEN_PLAIN;
        info.background_dist_m = max_range;
        info.clutter_level = 0.05;
        return info;
    }

    info.medium = hit.medium;
    info.land_cover = hit.land_cover;
    info.background_dist_m = hit.distance_m;
    const double base_clutter = clutter_from_land_cover(hit.land_cover);
    // Closer background increases texture clutter contrast impact on EO/IR tracking
    const double proximity_boost = std::clamp(1.15 - hit.distance_m / max_range * 0.35, 0.75, 1.15);
    info.clutter_level = std::clamp(base_clutter * proximity_boost, 0.0, 1.0);
    return info;
}

}  // namespace sim_core
