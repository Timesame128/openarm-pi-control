#include "../src/motion_limits.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace openarm_left_peer_recovery;
void require(bool value, const char* text) { if (!value) throw std::runtime_error(text); }
int main() {
  Pose anchor{}, command{}, sent{}, lower{}, upper{};
  lower.fill(-3.); upper.fill(3.);
  for (double amplitude : {.5, 3.}) {
    command = sent = anchor; command[3] = amplitude * DEG;
    require(bounded_step(command, anchor, lower, upper, .02, sent, 3, amplitude), "staged target rejected");
    command[3] += 1e-5;
    require(!bounded_step(command, anchor, lower, upper, .02, sent, 3, amplitude), "staged command limit ignored");
    require(!tracking_ok(3, (amplitude+.3)*DEG, 0, amplitude*DEG, 0, 3, amplitude), "staged feedback limit ignored");
    require(!tracking_ok(3, 0, 0, 0, 2.11, 3, amplitude), "staged torque cap ignored");
  }
  command = sent = anchor;
  require(!bounded_step(command, anchor, lower, upper, .02, sent, 3, 2.), "unsupported stage accepted");
  for (size_t selected : {size_t(3)}) {
    command = sent = anchor;
    command[selected] = 1. * DEG;
    require(bounded_step(command, anchor, lower, upper, .02, sent, selected), "valid excursion rejected");
    require(sent[selected] > 0 && sent[selected] <= .25 * DEG * .02 + 1e-12, "selected speed cap failed");
    for (size_t i = 0; i < 8; ++i) if (i != selected) require(sent[i] == 0, "cross-axis command");
    const auto saved = sent;
    command[7] = std::numeric_limits<double>::quiet_NaN();
    require(!bounded_step(command, anchor, lower, upper, .02, sent, selected) && sent == saved,
            "late-axis invalid value did not reject atomically");
    command = anchor; command[selected] = 1. * DEG + 1e-5;
    require(!bounded_step(command, anchor, lower, upper, .02, sent, selected), "excursion cap failed");
    command = anchor; command[(selected + 1) % 6] = .0031;
    require(!bounded_step(command, anchor, lower, upper, .02, sent, selected), "nonselected joint not frozen");
    command = anchor; command[7] = .002;
    require(!bounded_step(command, anchor, lower, upper, .02, sent, selected), "gripper command accepted");
    command = anchor;
    require(!bounded_step(command, anchor, lower, upper, .101, sent, selected), "late write accepted");
    require(!bounded_step(command, anchor, lower, upper,
                         std::numeric_limits<double>::quiet_NaN(), sent, selected), "nonfinite timing accepted");
  }
  sent = command = anchor;
  require(!bounded_step(command, anchor, lower, upper, .02, sent, 6), "J7 incorrectly selectable");
  command[3] = -.1 * DEG; lower[3] = 0;
  require(!bounded_step(command, anchor, lower, upper, .02, sent, 3), "absolute joint stop ignored");
  require(tracking_ok(3, .3 * DEG, 0, .4 * DEG, .5, 3), "valid selected feedback rejected");
  require(!tracking_ok(3, 1.3 * DEG, 0, .4 * DEG, .5, 3), "selected overtravel accepted");
  require(!tracking_ok(2, .51 * DEG, 0, 0, 0, 3), "nonselected motion accepted");
  require(tracking_ok(3, 0, 0, 0, 2.09, 3), "reviewed candidate cap is inconsistent");
  require(!tracking_ok(3, 0, 0, 0, 2.11, 3), "torque cap ignored");
  require(!tracking_ok(3, 0, 0, 0, std::numeric_limits<double>::quiet_NaN(), 3), "nonfinite torque accepted");
  std::cout << "Atomic eight-axis rejection, axis isolation, speed, timing, mechanical limits and feedback guards passed\n";
}
