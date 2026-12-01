#include "../src/motion_guard.hpp"
#include <iostream>
#include <limits>
using namespace openarm_left_commission;

#define CHECK(condition) do { if (!(condition)) { std::cerr << "Failed line " << __LINE__ << '\n'; return 1; } } while (0)

int main() {
  Pose reference{}, target{}, lower{}, upper{}, sent{};
  lower.fill(-1.0);
  upper.fill(1.0);
  target[6] = 0.01745329252;
  // A one-degree request must be slewed, never applied as a single jump.
  CHECK(bounded_step(target, reference, lower, upper, 0.02, sent));
  CHECK(sent[6] > 0 && sent[6] <= SPEED * 0.02 + 1e-12);
  for (size_t i = 0; i < 6; ++i) CHECK(sent[i] == 0.0);
  // Scheduling jitter cannot accumulate a larger single-step jump.
  auto before = sent;
  CHECK(bounded_step(target, reference, lower, upper, 0.08, sent));
  CHECK(sent[6] - before[6] <= SPEED * 0.02 + 1e-12);
  // Invalid later axes cannot partly modify earlier axes' targets.
  before = sent;
  target[6] = std::numeric_limits<double>::quiet_NaN();
  CHECK(!bounded_step(target, reference, lower, upper, 0.02, sent));
  CHECK(sent == before);
  target[6] = 0.01745329252;
  CHECK(!bounded_step(target, reference, lower, upper, 0.101, sent));
  CHECK(!bounded_step(target, reference, lower, upper, -0.01, sent));
  CHECK(sent == before);
  target[6] = WINDOW + 0.001;
  CHECK(!bounded_step(target, reference, lower, upper, 0.02, sent));
  target[6] = 0.01745329252;
  upper[6] = 0.01;
  CHECK(!bounded_step(target, reference, lower, upper, 0.02, sent));
  // A measured position that diverges from the commanded hold trips the guard.
  CHECK(tracking_ok(0.001, 0.0, 0.0));
  CHECK(!tracking_ok(TRACKING + 0.001, 0.0, 0.0));
  CHECK(!tracking_ok(WINDOW + TRACKING + 0.001, 0.0, WINDOW));
  CHECK(!tracking_ok(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0));
  std::cout << "Motion guard boundary checks passed (no hardware used)\n";
  return 0;
}
