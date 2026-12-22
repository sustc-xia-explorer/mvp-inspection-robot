// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Simulator-only passive telemetry. Serialize *after* planner timing.
#include "neupan/neupan_planner.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace neupan::timing {
inline void traceFrame(const NeuPANPlanner& planner, const NeuPANPlanner::Info& info) {
  static const bool capture=std::getenv("NEUPAN_FRAME_TRACE")!=nullptr;
  if (!capture) return;
  std::ostringstream line;
  line << std::setprecision(6) << "FRAME {" << "\"phase\":" << std::quoted(info.motion_phase)
       << ",\"reason\":" << std::quoted(info.local_avoidance_reason)
       << ",\"policy\":" << std::quoted(info.local_avoidance_strategy)
       << ",\"wait\":" << info.local_avoidance_blocked
       << ",\"conflict\":" << info.crossing_conflict
       << ",\"offset\":" << info.passage_offset << ",\"dune_count\":" << info.dune_points.cols();
  const auto writeXY=[&](const char* label,const auto& matrix) {
    line << ',' << std::quoted(label) << ":[";
    for (int i=0;info.solved && i<matrix.cols();++i) {
      if (i) line << ',';
      line << '[' << matrix(0,i) << ',' << matrix(1,i) << ']';
    }
    line << ']';
  };
  writeXY("plan",info.opt_s);
  writeXY("ref",info.ref_s);
  writeXY("controls",info.opt_u);
  writeXY("nrmp",info.nrmp_points);
  line << ",\"tracks\":[";
  bool comma=false;
  // Track flags are 0 for observed, 1 for an occlusion extrapolation and
  // 2 for acceleration evidence before the normal motion label. The
  // possible leading speed is separate from the measured displacement.
  auto track=[&](const auto& s,int flag,const Vec2& v,const Vec2& growth) {
    if (comma) line << ',';
    line << '[' << s.center.x() << ',' << s.center.y() << ',' << s.radius
         << ',' << v.x() << ',' << v.y() << ',' << flag
         << ',' << growth.x() << ',' << growth.y() << ']';
    comma=true;
  };
  if (!info.arrive && info.opt_s.cols()) {
    const auto& prediction=planner.obstaclePrediction();
    for (const auto& s:prediction.surfaces) {
      if (s.velocity.isZero() && !s.growth.isZero()) track(s,2,s.observed_velocity,s.growth);
      else if (s.moved) track(s,0,s.velocity,s.growth);
    }
    for (const auto& s:prediction.occluded) track(s,1,s.velocity,Vec2::Zero());
  }
  line << "]}\n";
  std::clog << line.str();
}
}  // namespace neupan::timing
