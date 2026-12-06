// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <vector>
#include <string>
#include "neupan/types.hpp"

namespace neupan {

// Repair a locally blocked reference, using only the current obstacle cloud.
// This supplies a non-straight initialization to DUNE/NRMP; it never edits the
// global path, relaxes collision limits, or authorizes reverse/spin motion.
struct LocalAvoidanceOptions {
  bool enabled = false;
  double preview_distance = 5.0;
  double clearance_margin = 0.16;
  double replan_margin = 0.04;
  double maximum_offset = 1.6;
  double sample_spacing = 0.05;
};

struct LocalDetour {
  bool blocked = false;
  bool changed = false;
  int side = 0;
  int candidates = 0;
  double clearance = 0.0;
  double heading_error = 0.0;
  int search_attempts = 0, expanded = 0, bounds_rejected = 0;
  std::string reason = "clear", strategy = "none";
  size_t original_segment = 0;
  std::vector<Vec2> route;
};

LocalDetour proposeLocalDetour(const Vec3& state,
    const std::vector<Vec2>& route, size_t segment, const Mat2X& obstacles,
    double length, double width, double collision_threshold,
    double curvature_limit, const LocalAvoidanceOptions& options,
    int preferred_side = 0, bool allow_search = true);

// Reconnect from the ACTUAL pose to forward anchors on the immutable original
// reference. Every connector is checked for rolling curvature and clearance.
LocalDetour reconnectLocalRoute(const Vec3& state,
    const std::vector<Vec2>& original, size_t segment, const Mat2X& obstacles,
    double length, double width, double collision_threshold,
    double curvature_limit, const LocalAvoidanceOptions& options,
    double corner_angle, bool require_original_clear = false);

}  // namespace neupan
