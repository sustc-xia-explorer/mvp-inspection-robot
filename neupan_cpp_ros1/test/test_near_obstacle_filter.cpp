#include "../src/near_obstacle_filter.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace neupan_perception;

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

int main() {
  const std::array<double, 2> lower{-0.2475, -0.18}, upper{0.2475, 0.18};
  require(std::abs(distanceToFootprint(.3475, 0., lower, upper) - .1) < 1e-9,
          "front distance must be measured from the body, not the sensor");
  require(std::abs(distanceToFootprint(0., -.28, lower, upper) - .1) < 1e-9,
          "right side must use the width of the footprint");
  require(std::abs(distanceToFootprint(.3675, .34, lower, upper) - .2) < 1e-9,
          "corner distance must be Euclidean, not square padding");

  // IDs in the intensity field distinguish retained points without reordering.
  const std::vector<std::array<float, 4>> input{
      {0.f, 0.f, .4f, 1.f},           // Inside body.
      {.3475f, 0.f, .4f, 2.f},        // Front +10 cm, >20 cm from base origin.
      {-.4475f, 0.f, .4f, 3.f},       // Rear +20 cm boundary.
      {0.f, .38f, .4f, 4.f},          // Left +20 cm boundary.
      {.3675f, .34f, .4f, 5.f},       // Corner +20 cm boundary.
      {.4476f, 0.f, .4f, 6.f},        // Front +20.01 cm: retain.
      {.3675f, .35f, .4f, 7.f},       // Within square padding but >20 cm away.
      {0.f, -.381f, .4f, 8.f},        // Right +20.1 cm: retain.
      {.6975f, 0.f, .4f, 9.f}};       // Front +45 cm: retain.
  auto points = input;
  require(removeNearFootprint(points, lower, upper, .2) == 5, "wrong exclusion count");
  require(points.size() == 4 && points[0][3] == 6 && points[1][3] == 7 &&
              points[2][3] == 8 && points[3][3] == 9,
          "obstacles outside the requested zone must be retained");
  points = input;
  require(removeNearFootprint(points, lower, upper, 0.) == 0 && points == input,
          "zero clearance must preserve the previous behavior");
  for (double invalid : {-1., std::numeric_limits<double>::quiet_NaN()}) {
    bool rejected = false;
    try { removeNearFootprint(points, lower, upper, invalid); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "invalid cutoffs must not be accepted");
  }
  std::cout << "PASS: 20 cm body clearance, all sides/corners/boundary, outside points retained, zero disabled\n";
}
