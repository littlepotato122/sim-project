#include "sim_core/coordinates.hpp"

#include <algorithm>
#include <cmath>

namespace sim_core {

CoordinateFrame::CoordinateFrame(const LlaCoord& origin_lla)
    : origin_lla_(origin_lla), origin_ecef_(lla_to_ecef(origin_lla)) {
    const double lat = deg_to_rad(origin_lla.lat_deg);
    const double lon = deg_to_rad(origin_lla.lon_deg);
    const double sin_lat = std::sin(lat);
    const double cos_lat = std::cos(lat);
    const double sin_lon = std::sin(lon);
    const double cos_lon = std::cos(lon);

    // Columns of ENU->ECEF rotation matrix are East, North, Up unit vectors in ECEF.
    rot_enu_to_ecef_ << -sin_lon, -sin_lat * cos_lon, cos_lat * cos_lon,
                         cos_lon, -sin_lat * sin_lon, cos_lat * sin_lon,
                         0.0,      cos_lat,           sin_lat;
    rot_ecef_to_enu_ = rot_enu_to_ecef_.transpose();
}

Vec3 CoordinateFrame::lla_to_ecef(const LlaCoord& lla) {
    const double lat = deg_to_rad(lla.lat_deg);
    const double lon = deg_to_rad(lla.lon_deg);
    const double sin_lat = std::sin(lat);
    const double cos_lat = std::cos(lat);
    const double sin_lon = std::sin(lon);
    const double cos_lon = std::cos(lon);

    const double N = kSemiMajorAxis / std::sqrt(1.0 - kEccentricitySq * sin_lat * sin_lat);
    const double x = (N + lla.alt_m) * cos_lat * cos_lon;
    const double y = (N + lla.alt_m) * cos_lat * sin_lon;
    const double z = (N * (1.0 - kEccentricitySq) + lla.alt_m) * sin_lat;
    return Vec3{x, y, z};
}

LlaCoord CoordinateFrame::ecef_to_lla(const Vec3& ecef) {
    const double x = ecef.x();
    const double y = ecef.y();
    const double z = ecef.z();
    const double p = std::hypot(x, y);

    if (p < 1e-12) {
        const double lat_deg = (z >= 0.0) ? 90.0 : -90.0;
        const double alt_m = std::abs(z) - kSemiMinorAxis;
        return LlaCoord{lat_deg, 0.0, alt_m};
    }

    const double lon = std::atan2(y, x);
    // Iterative geodetic conversion converging to < 1e-13 rad (~sub-micrometer)
    double lat = std::atan2(z, p * (1.0 - kEccentricitySq));
    double alt = 0.0;
    for (int i = 0; i < 8; ++i) {
        const double sin_lat = std::sin(lat);
        const double N = kSemiMajorAxis / std::sqrt(1.0 - kEccentricitySq * sin_lat * sin_lat);
        alt = p / std::max(std::cos(lat), 1e-12) - N;
        const double next_lat = std::atan2(z, p * (1.0 - kEccentricitySq * (N / (N + alt))));
        if (std::abs(next_lat - lat) < 1e-13) {
            lat = next_lat;
            break;
        }
        lat = next_lat;
    }
    const double sin_lat = std::sin(lat);
    const double N = kSemiMajorAxis / std::sqrt(1.0 - kEccentricitySq * sin_lat * sin_lat);
    if (std::abs(std::cos(lat)) > 1e-6) {
        alt = p / std::cos(lat) - N;
    } else {
        alt = z / sin_lat - N * (1.0 - kEccentricitySq);
    }

    return LlaCoord{rad_to_deg(lat), rad_to_deg(lon), alt};
}

Vec3 CoordinateFrame::enu_to_ecef(const Vec3& enu) const {
    return origin_ecef_ + rot_enu_to_ecef_ * enu;
}

Vec3 CoordinateFrame::ecef_to_enu(const Vec3& ecef) const {
    return rot_ecef_to_enu_ * (ecef - origin_ecef_);
}

LlaCoord CoordinateFrame::enu_to_lla(const Vec3& enu) const {
    return ecef_to_lla(enu_to_ecef(enu));
}

Vec3 CoordinateFrame::lla_to_enu(const LlaCoord& lla) const {
    return ecef_to_enu(lla_to_ecef(lla));
}

Quat CoordinateFrame::hpr_deg_to_quat(const HprDeg& hpr) {
    // At heading=0 (North), pitch=0, roll=0:
    //   BODY +X (forward) -> ENU +Y (North)
    //   BODY +Y (left)    -> ENU -X (West)
    //   BODY +Z (up)      -> ENU +Z (Up)
    // Heading CW around +Z is yaw = pi/2 - heading_rad in ENU CCW convention.
    const double h = deg_to_rad(hpr.heading_deg);
    const double p = deg_to_rad(hpr.pitch_deg);
    const double r = deg_to_rad(hpr.roll_deg);

    const double yaw = 0.5 * kPi - h;
    // Pitch nose-up around BODY +Y(left) in right-hand FLU is negative angle around +Y
    const double q_pitch_angle = -p;
    // Roll right-wing-down around BODY +X(forward) in right-hand FLU is positive angle around +X
    const double q_roll_angle = r;

    const Quat q_yaw(Eigen::AngleAxisd(yaw, Vec3::UnitZ()));
    const Quat q_pitch(Eigen::AngleAxisd(q_pitch_angle, Vec3::UnitY()));
    const Quat q_roll(Eigen::AngleAxisd(q_roll_angle, Vec3::UnitX()));

    Quat q = q_yaw * q_pitch * q_roll;
    q.normalize();
    return q;
}

HprDeg CoordinateFrame::quat_to_hpr_deg(const Quat& q_in) {
    const Quat q = q_in.normalized();
    const Vec3 fwd = q * Vec3::UnitX();
    const Vec3 left = q * Vec3::UnitY();
    const Vec3 up = q * Vec3::UnitZ();

    double heading_rad = std::atan2(fwd.x(), fwd.y());  // CW from North (+Y)
    if (heading_rad < 0.0) heading_rad += 2.0 * kPi;

    const double horiz = std::hypot(fwd.x(), fwd.y());
    const double pitch_rad = std::atan2(fwd.z(), horiz);

    // Construct zero-roll reference left and up vectors orthogonal to fwd
    const Vec3 world_up = Vec3::UnitZ();
    Vec3 ref_left = world_up.cross(fwd);
    double roll_rad = 0.0;
    if (ref_left.norm() > 1e-6) {
        ref_left.normalize();
        const Vec3 ref_up = fwd.cross(ref_left).normalized();
        // Positive roll (right wing down) moves left vector toward ref_up
        roll_rad = std::atan2(left.dot(ref_up), left.dot(ref_left));
    } else {
        // Near vertical gimbal-lock fallback
        roll_rad = std::atan2(up.y(), up.x());
    }

    return HprDeg{rad_to_deg(heading_rad), rad_to_deg(pitch_rad), rad_to_deg(roll_rad)};
}

Quat CoordinateFrame::quat_from_forward_enu(const Vec3& forward_enu) {
    if (forward_enu.squaredNorm() < 1e-12) {
        return Quat::Identity();
    }
    const Vec3 fwd = forward_enu.normalized();
    double heading_rad = std::atan2(fwd.x(), fwd.y());
    if (heading_rad < 0.0) heading_rad += 2.0 * kPi;
    const double pitch_rad = std::atan2(fwd.z(), std::hypot(fwd.x(), fwd.y()));
    return hpr_deg_to_quat(HprDeg{rad_to_deg(heading_rad), rad_to_deg(pitch_rad), 0.0});
}

}  // namespace sim_core
