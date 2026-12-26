#pragma once
#include <array>
#include <cmath>

namespace replay {
using Vec3 = std::array<double,3>;
inline Vec3 user_force(Vec3 f, Vec3 rpy) {
    // Rz(yaw) Ry(pitch) Rx(roll), tool components -> user components
    const double a=rpy[0], b=rpy[1], c=rpy[2];
    const double y=std::cos(a)*f[1]-std::sin(a)*f[2];
    const double z=std::sin(a)*f[1]+std::cos(a)*f[2];
    const double xx=std::cos(b)*f[0]+std::sin(b)*z;
    return {std::cos(c)*xx-std::sin(c)*y,std::sin(c)*xx+std::cos(c)*y,
            -std::sin(b)*f[0]+std::cos(b)*z};
}
} // namespace replay
