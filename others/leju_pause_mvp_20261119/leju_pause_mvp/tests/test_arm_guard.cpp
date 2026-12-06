#include "jaka_driver/mvp_velocity_guard.hpp"
#include <cassert>
#include <limits>

int main()
{
    leju_mvp::VelocityGuard guard;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    assert(!guard.accept(8, 1, 0.0, 0.01, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 1, 0.11, 0, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 1, -0.05, 0, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 1, 0.01, nan, 0, 0, 0, 0, 0));
    assert(guard.accept(8, 1, 0.01, 0, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 1, 0.01, 0.01, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 2, 0.01, 0.01, 0, 0, 0, 0, 0.01));
    assert(guard.accept(8, 2, 0.01, 0.01, 0, 0, 0, 0, 0));
    guard.invalidate();
    assert(guard.rearm_required());
    assert(guard.accept(8, 3, 0.01, 0, 0, 0, 0, 0, 0));
    assert(!guard.accept(8, 4, 0.01, 0.01, 0, 0, 0, 0, 0));
    assert(!guard.accept(9, 1, 0.01, 0.01, 0, 0, 0, 0, 0));
    assert(guard.accept(9, 1, 0.01, 0, 0, 0, 0, 0, 0));
    assert(!guard.rearm_required());
    assert(!guard.accept(8, 12, 0.01, 0, 0, 0, 0, 0, 0));
    assert(guard.accept(9, 2, 0.01, 0.01, 0, 0, 0, 0, 0));
}
