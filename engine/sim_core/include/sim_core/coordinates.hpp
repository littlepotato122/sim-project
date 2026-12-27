#pragma once

#include "sim_core/types.hpp"

namespace sim_core {

// Single source of truth for ENU <-> ECEF <-> WGS84 and attitude conversions.
// WGS84 ellipsoid parameters: a = 6378137.0 m, f = 1 / 298.257223563
class CoordinateFrame {
public:
    static constexpr double kSemiMajorAxis = 6378137.0;
    static constexpr double kFlattening = 1.0 / 298.257223563;
    static constexpr double kEccentricitySq = kFlattening * (2.0 - kFlattening);
    static constexpr double kSemiMinorAxis = kSemiMajorAxis * (1.0 - kFlattening);

    explicit CoordinateFrame(const LlaCoord& origin_lla);
    CoordinateFrame() : CoordinateFrame(LlaCoord{30.0, 104.0, 0.0}) {}

    const LlaCoord& origin() const { return origin_lla_; }
    const Vec3& origin_ecef() const { return origin_ecef_; }

    static Vec3 lla_to_ecef(const LlaCoord& lla);
    static LlaCoord ecef_to_lla(const Vec3& ecef);

    Vec3 enu_to_ecef(const Vec3& enu) const;
    Vec3 ecef_to_enu(const Vec3& ecef) const;

    LlaCoord enu_to_lla(const Vec3& enu) const;
    Vec3 lla_to_enu(const LlaCoord& lla) const;

    // Converts heading (CW from North), pitch (+nose up), roll (+right wing down)
    // to unit quaternion rotating BODY(FLU: +X Forward, +Y Left, +Z Up) into ENU(+X East, +Y North, +Z Up).
    static Quat hpr_deg_to_quat(const HprDeg& hpr);
    static HprDeg quat_to_hpr_deg(const Quat& q);

    // Builds an orientation quaternion aligned with a forward direction vector (zero roll).
    static Quat quat_from_forward_enu(const Vec3& forward_enu);

private:
    LlaCoord origin_lla_;
    Vec3 origin_ecef_;
    Eigen::Matrix3d rot_enu_to_ecef_;
    Eigen::Matrix3d rot_ecef_to_enu_;
};

}  // namespace sim_core
