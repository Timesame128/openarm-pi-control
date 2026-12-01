#pragma once
#include <cmath>
inline bool valid_measurement_target(double baseline, double start, double offset) {
  return std::isfinite(baseline) && std::isfinite(start) && std::isfinite(offset) &&
    std::abs(offset) > 0 && std::abs(offset) <= 0.1 &&
    start >= baseline - 0.02 && start <= baseline + 0.20 &&
    start + offset >= baseline - 0.02 && start + offset <= baseline + 0.20 &&
    start + offset >= -0.4 && start + offset <= 1.0472;
}
