#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace openarm_left_real {
using Pose = std::array<double, 8>;
constexpr double DEG = 0.017453292519943295;
inline bool bounded_step(const Pose& command, const Pose& anchor, const Pose& lower,
                         const Pose& upper, double elapsed, Pose& sent) {
  if (!std::isfinite(elapsed) || elapsed < 0 || elapsed > 0.1) return false;
  for (size_t i = 0; i < 8; ++i) {
    const double low = i == 7 ? anchor[i] - 0.01 : anchor[i] - 2 * DEG;
    const double high = i == 7 ? anchor[i] + 0.10 : anchor[i] + 2 * DEG;
    if (!std::isfinite(command[i]) || !std::isfinite(sent[i]) ||
        command[i] < lower[i] || command[i] > upper[i] ||
        command[i] < low || command[i] > high ||
        (i < 6 && std::abs(command[i] - anchor[i]) > 0.003)) return false;
  }
  for (size_t i = 0; i < 8; ++i) {
    const double step = (i == 7 ? 0.025 : DEG) * std::min(elapsed, 0.02);
    sent[i] += std::clamp(command[i] - sent[i], -step, step);
  }
  return true;
}
inline bool tracking_ok(size_t i, double position, double anchor, double sent, double torque) {
  if (!std::isfinite(position) || !std::isfinite(torque)) return false;
  if (i == 7) return position >= anchor - 0.03 && position <= anchor + 0.13 &&
                     std::abs(position - sent) <= 0.12 && std::abs(torque) <= 0.6;
  return std::abs(position - anchor) <= 1.5 * DEG && std::abs(position - sent) <= 3 * DEG;
}
}  // namespace openarm_left_real
