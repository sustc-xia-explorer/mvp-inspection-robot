#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace neupan_perception {

// Horizontal distance to the rectangle in base_link, zero inside the footprint.
// A circular sensor-origin cutoff would not exclude the same area around a car.
inline double distanceToFootprint(double x, double y,
                                 const std::array<double, 2>& lower,
                                 const std::array<double, 2>& upper) {
  const double dx = std::max({lower[0] - x, 0.0, x - upper[0]});
  const double dy = std::max({lower[1] - y, 0.0, y - upper[1]});
  return std::hypot(dx, dy);
}

// Use only on the obstacle branch, after publishing the localization input.
inline size_t removeNearFootprint(std::vector<std::array<float, 4>>& points,
                                  const std::array<double, 2>& lower,
                                  const std::array<double, 2>& upper,
                                  double clearance) {
  if (!std::isfinite(clearance) || clearance < 0.0)
    throw std::invalid_argument("obstacle_min_clearance must be finite and nonnegative");
  for (size_t i = 0; i < 2; ++i)
    if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] >= upper[i])
      throw std::invalid_argument("invalid obstacle footprint bounds");
  if (clearance == 0.0) return 0;  // Preserve other robots' existing input by default.
  const auto before = points.size();
  points.erase(std::remove_if(points.begin(), points.end(), [&](const auto& p) {
    // PointCloud2 stores float coordinates; include the requested boundary.
    return distanceToFootprint(p[0], p[1], lower, upper) <= clearance + 1e-6;
  }), points.end());
  return before - points.size();
}

}  // namespace neupan_perception
