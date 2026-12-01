#pragma once
#include <cmath>
#include <algorithm>
inline double bounded_kp(double error, double ramp) {
  if (!std::isfinite(error) || !std::isfinite(ramp) || ramp < 0 || ramp > 1) return 0;
  return std::min(30.0 * ramp, 0.20 / std::max(std::abs(error), 1e-9));
}
inline bool valid_stroke_target(double start, double target) {
  return std::isfinite(start) && std::isfinite(target) &&
    start >= -0.01 && start <= 0.7954 &&
    (target == 0.0 || target == 0.7854);
}
inline bool safe_stroke_feedback(double q, double dq, double torque, double sent,
                                unsigned status, double dt, double age, double heartbeat_age) {
  return std::isfinite(q) && std::isfinite(dq) && std::isfinite(torque) &&
    std::isfinite(sent) && std::isfinite(dt) && std::isfinite(age) && std::isfinite(heartbeat_age) &&
    q >= -0.015 && q <= 0.8004 && sent >= 0 && sent <= 0.7854 &&
    std::abs(q - sent) <= 0.06 && std::abs(dq) <= 0.5 && std::abs(torque) <= 0.35 &&
    status == 1 && dt >= 0 && dt <= 0.1 && age >= 0 && age <= 45 &&
    heartbeat_age >= 0 && heartbeat_age <= 0.4;
}
