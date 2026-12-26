#include <cassert>
#include <limits>
#include "jaka_driver/servo_guard.hpp"

int main()
{
  using jaka_guard::inputs_fresh;
  assert(!inputs_fresh(10.0, 0.0, 9.9, 0.25));
  assert(!inputs_fresh(10.0, 9.9, 0.0, 0.25));
  assert(inputs_fresh(10.0, 9.8, 9.9, 0.25));
  assert(!inputs_fresh(10.0, 9.7, 9.9, 0.25));
  assert(!inputs_fresh(10.0, 9.9, 9.7, 0.25));
  assert(!inputs_fresh(10.0, 10.1, 9.9, 0.25));
  assert(!inputs_fresh(10.0, 9.9, 9.9, 0.0));
  assert(!inputs_fresh(10.0, std::numeric_limits<double>::quiet_NaN(), 9.9, 0.25));
}
