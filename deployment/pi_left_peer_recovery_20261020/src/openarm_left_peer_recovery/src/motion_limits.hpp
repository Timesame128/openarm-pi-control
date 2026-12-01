#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace openarm_left_peer_recovery {
using Pose = std::array<double, 8>;
constexpr double DEG = 0.017453292519943295;
inline bool bounded_step(const Pose& command, const Pose& anchor, const Pose& lower,
                         const Pose& upper, double elapsed, Pose& sent, size_t selected, double excursion_deg=1.) {
  if ((excursion_deg != .5 && excursion_deg != 1. && excursion_deg != 3.) || selected != 3 || !std::isfinite(elapsed) || elapsed < 0 || elapsed > .1) return false;
  // Validate every axis before updating any output: reject the complete vector.
  for (size_t i = 0; i < 8; ++i) {
    const double low = anchor[i] - (i == selected ? .15 * DEG : i == 7 ? .001 : .003);
    const double high = anchor[i] + (i == selected ? excursion_deg * DEG : i == 7 ? .001 : .003);
    if (!std::isfinite(command[i]) || !std::isfinite(anchor[i]) || !std::isfinite(sent[i]) ||
        !std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] >= upper[i] ||
        command[i] < lower[i] || command[i] > upper[i] || command[i] < low - 1e-9 || command[i] > high + 1e-9 ||
        sent[i] < low - 1e-9 || sent[i] > high + 1e-9) return false;
  }
  for (size_t i = 0; i < 8; ++i) {
    const double speed = i == selected ? .25 * DEG : i == 7 ? .002 : .10 * DEG;
    const double step = speed * std::min(elapsed, .02);
    sent[i] += std::clamp(command[i] - sent[i], -step, step);
  }
  return true;
}
inline bool tracking_ok(size_t i, double position, double anchor, double sent,
                        double torque, size_t selected, double excursion_deg=1.) {
  if (i > 7 || (excursion_deg != .5 && excursion_deg != 1. && excursion_deg != 3.) || selected != 3 || !std::isfinite(position) || !std::isfinite(anchor) ||
      !std::isfinite(sent) || !std::isfinite(torque)) return false;
  const double cap = i < 3 ? 3. : i == 3 ? 2.1 : i < 7 ? .7 : .4;
  if (std::abs(torque) > cap) return false;
  if (i == 7) return std::abs(position - anchor) <= .025 && std::abs(position - sent) <= .03;
  if (i == selected) return position >= anchor - .15 * DEG && position <= anchor + (excursion_deg + .25) * DEG &&
                           std::abs(position - sent) <= .75 * DEG;
  return std::abs(position - anchor) <= .5 * DEG && std::abs(position - sent) <= .5 * DEG;
}
}  // namespace openarm_left_peer_recovery
