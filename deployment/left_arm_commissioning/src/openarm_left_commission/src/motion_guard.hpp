#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace openarm_left_commission {
constexpr double SPEED = 0.01745329252;
constexpr double WINDOW = 0.05235987756;
constexpr double TRACKING = 0.05235987756;
using Pose = std::array<double, 7>;

inline bool bounded_step(const Pose& command, const Pose& reference, const Pose& lower,
                         const Pose& upper, double elapsed, Pose& sent) {
  if (!std::isfinite(elapsed) || elapsed < 0 || elapsed > 0.1) return false;
  for (size_t i = 0; i < sent.size(); ++i) {
    if (!std::isfinite(command[i]) || !std::isfinite(sent[i]) ||
        command[i] < lower[i] || command[i] > upper[i] ||
        std::abs(command[i] - reference[i]) > WINDOW) return false;
  }
  const double step = SPEED * std::min(elapsed, 0.02);
  for (size_t i = 0; i < sent.size(); ++i)
    sent[i] += std::clamp(command[i] - sent[i], -step, step);
  return true;
}

inline bool tracking_ok(double position, double reference, double sent) {
  return std::isfinite(position) && std::abs(position - reference) <= WINDOW + TRACKING &&
         std::abs(position - sent) <= TRACKING;
}
}  // namespace openarm_left_commission
