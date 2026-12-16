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
  // Zero preserves the original bow lattice (first offset 0.30 m).
  double fine_offset_step = 0.;
  // Optional distance to keep free on the approach to a shared opening.
  double passing_standoff = 0.;
  // V5: a reduced-speed lane through a measured opening. Zero disables it.
  double passage_width = 0., passage_speed = .10;
  double passage_max_offset = .42, passage_min_margin = .02;
  double min_cruise_speed = 0.;
};

struct Passage {
  Vec2 center=Vec2::Zero(), axis=Vec2::Zero();
  double offset=0.,span=0.,right=0.,left=0.;
  bool active() const { return span>0.; }
  double ahead(const Vec3& pose) const { return (center-pose.head<2>()).dot(axis); }
  double sideClearance(const Vec3& pose,double length,double width) const;
};

// Use two measured sides, never the simulator's map or actor labels.
Passage findPassage(const Vec3& pose,const Vec2& start,const Vec2& end,
    const Mat2X& points,double length,double width,double threshold,
    double curvature_limit,const LocalAvoidanceOptions& opt);
std::vector<Vec2> passageRoute(const Passage& passage,const std::vector<Vec2>& original,
                              size_t segment,double spacing,double length);

struct PassingBay {
  std::vector<Vec2> approach;
  Vec2 opening=Vec2::Zero(),axis=Vec2::Zero();
  int side=0;
};

// A compact object occupying the exit of a single-file passage may approach
// through it. Find a reachable place to yield on the near side of the opening.
PassingBay findPassingBay(const Vec3& pose,const Vec2& goal,const Mat2X& points,
    double length,double width,double threshold,double curvature_limit,
    const LocalAvoidanceOptions& options);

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
