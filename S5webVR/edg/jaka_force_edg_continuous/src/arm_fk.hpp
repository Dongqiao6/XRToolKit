#pragma once

#include <array>
#include <cmath>

// Encoder-derived left/right TCP pose. No SDK, network or motion dependencies.
// Same chain as jaka_edg_realtime/scripts/mapping.py and jaka_s5_dual.urdf
// SHA256 c064439dc9dd30d04c807d517fa23c0b0b2786dbe917f43b410af876b4eb303f.
namespace force_edg { enum class Side { Left, Right }; }
namespace arm_fk {
using Six = std::array<double, 6>;
struct Pose {
    // Origin and axes are URDF base_link. Compare displacement from a measured
    // baseline, since the controller's user frame has a different origin.
    std::array<double, 3> xyz_mm;
    std::array<double, 3> rpy;  // radians, R_tool_to_base = Rz(yaw) Ry(pitch) Rx(roll)
};

inline Pose measure(const Six& q_rad, force_edg::Side side) {
    const bool right=side==force_edg::Side::Right;
    // Right-multiply the local transforms, retaining the URDF's rounded angles.
    double R[3][3] = {{1,0,0}, {0,1,0}, {0,0,1}};
    Pose p{};
    const auto translate = [&](double x, double y, double z) {
        for (int i = 0; i < 3; ++i)
            p.xyz_mm[i] += R[i][0]*x + R[i][1]*y + R[i][2]*z;
    };
    const auto rotate = [&](int axis, double angle) {
        const int a = (axis + 1) % 3, b = (axis + 2) % 3;
        const double c = std::cos(angle), s = std::sin(angle);
        for (auto& row : R) {
            const double u = row[a], v = row[b];
            row[a] = c*u + s*v;
            row[b] = c*v - s*u;
        }
    };
    translate(-30.2, right?-95:95, 1304);
    rotate(1, -1.57079632679);
    rotate(0, right?1.57079632679:-1.57079632679);
    // Both arms: fixed origin (mm), roll, then joint Z.
    constexpr double origin[6][4] = {
        {0, -0.22535, 120.15, 0}, {0, 0, 0, 1.5708},
        {430, 0, 0, 0}, {368.5, 0, -114, 0},
        {0, -113.5, 0, 1.5708}, {0.26137, 117.5, 0.25782, -1.5708}
    };
    for (int i = 0; i < 6; ++i) {
        const auto& o = origin[i];
        translate(o[0], o[1], o[2]);
        if (o[3] != 0) rotate(0, o[3]);
        rotate(2, q_rad[i]);
    }
    translate(0, 0, 180);  // Both tools in the recorded controller configuration
    rotate(2, (right?3.:1.)*0.78539816339744830962);
    const double cp = std::hypot(R[0][0], R[1][0]);
    // At gimbal lock use roll = 0, retaining the combined yaw/roll angle.
    p.rpy = {cp < 1e-12 ? 0.0 : std::atan2(R[2][1], R[2][2]),
             std::atan2(-R[2][0], cp),
             cp < 1e-12 ? std::atan2(-R[0][1], R[1][1])
                        : std::atan2(R[1][0], R[0][0])};
    return p;
}
}  // namespace arm_fk
