#include "measurement_guard.hpp"
#include <limits>
#include <stdexcept>
void check(bool value) { if (!value) throw std::runtime_error("measurement guard test failed"); }
int main() {
  check(valid_measurement_target(.104, .254, -.06));
  check(valid_measurement_target(.104, .104, .1));
  check(!valid_measurement_target(.104, .254, .1));
  check(!valid_measurement_target(.104, .104, -.1));
  check(!valid_measurement_target(.104, .104, .101));
  check(!valid_measurement_target(.104, .104, 0));
  check(!valid_measurement_target(.104, .104, std::numeric_limits<double>::quiet_NaN()));
  return 0;
}
