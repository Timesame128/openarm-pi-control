#include "../src/motion_limits.hpp"
#include <iostream>
#include <limits>
using namespace openarm_left_real;
#define CHECK(x) do { if (!(x)) { std::cerr << "Failed line " << __LINE__ << '\n'; return 1; } } while (0)
int main() {
  Pose anchor{}, command{}, sent{}, lower{}, upper{};
  lower.fill(-1); upper.fill(1); command[6] = DEG; command[7] = 0.08;
  CHECK(bounded_step(command, anchor, lower, upper, 0.02, sent));
  CHECK(sent[6] <= DEG * 0.02 && sent[7] <= 0.025 * 0.02);
  auto before = sent;
  command[7] = std::numeric_limits<double>::quiet_NaN();
  CHECK(!bounded_step(command, anchor, lower, upper, 0.02, sent) && sent == before);
  command[7] = 0.08;
  CHECK(!bounded_step(command, anchor, lower, upper, 0.101, sent) && sent == before);
  command[7] = 0.101;
  CHECK(!bounded_step(command, anchor, lower, upper, 0.02, sent));
  command[7] = -0.011;
  CHECK(!bounded_step(command, anchor, lower, upper, 0.02, sent));
  command[7] = 0.08; command[0] = 0.004;
  CHECK(!bounded_step(command, anchor, lower, upper, 0.02, sent));
  command[0] = 0; upper[6] = 0.01;
  CHECK(!bounded_step(command, anchor, lower, upper, 0.02, sent));
  CHECK(tracking_ok(7, 0.08, 0, 0.08, 0.5));
  CHECK(!tracking_ok(7, 0.08, 0, 0.08, 0.61));
  CHECK(!tracking_ok(7, 0.14, 0, 0.10, 0));
  CHECK(!tracking_ok(6, 1.6 * DEG, 0, DEG, 0));
  std::cout << "Eight-axis limits: atomic rejection, frozen proximal joints, speed, position, torque passed\n";
}
