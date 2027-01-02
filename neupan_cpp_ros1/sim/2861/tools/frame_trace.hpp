// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Simulator-only passive telemetry. Serialize *after* planner timing.
#include "neupan/neupan_planner.hpp"
#include "neupan/held_departure.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace neupan::timing {
inline void traceFrame(const NeuPANPlanner& planner, const NeuPANPlanner::Info& info,
                       const HeldDeparture& departure) {
  static const bool capture=std::getenv("NEUPAN_FRAME_TRACE")!=nullptr;
  if (!capture) return;
  std::ostringstream line;
  line << std::setprecision(6) << "FRAME {" << "\"phase\":" << std::quoted(info.motion_phase)
       << ",\"reason\":" << std::quoted(info.local_avoidance_reason)
       << ",\"policy\":" << std::quoted(info.local_avoidance_strategy)
       << ",\"wait\":" << info.local_avoidance_blocked
       << ",\"conflict\":" << info.crossing_conflict
       << ",\"offset\":" << info.passage_offset << ",\"dune_count\":" << info.dune_points.cols();
  if (info.solved && !iterations.empty() && iterations.back().slow) {
    const auto& q=iterations.back();
    line << ",\"slow_qp\":[" << q.requested_speed << ',' << q.speed_dual
         << ',' << q.along_obstacles << ']';
  }
  if (!side_fits.empty()) {
    line << ",\"shoulder_fits\":[";
    bool first=true;
    for (const auto& s:side_fits) {
      if (!first) line << ',';
      line << '[' << s.id << ',' << s.x << ',' << s.y << ',' << s.r << ']';
      first=false;
    }
    line << ']';
  }
  const auto writeXY=[&](const char* label,const auto& matrix) {
    line << ',' << std::quoted(label) << ":[";
    for (int i=0;info.solved && i<matrix.cols();++i) {
      if (i) line << ',';
      line << '[' << matrix(0,i) << ',' << matrix(1,i) << ']';
    }
    line << ']';
  };
  line << ",\"planning_pose\":[" << info.planning_pose.x() << ','
       << info.planning_pose.y() << ',' << info.planning_pose.z()
       << "],\"feedback_weight\":" << info.feedback_weight
       << ",\"terminal_duration\":" << info.terminal_duration
       << ",\"open_reference\":" << info.approach_cap
       << ",\"open_corner\":" << int(info.open_corner)
       << ",\"cautious_corner\":" << int(info.cautious_corner)
       << ",\"group_offset\":" << info.group_offset
       << ",\"longitudinal_slew\":" << info.longitudinal_slew
       << ",\"limit_center\":[" << info.limiting_center.x() << ',' << info.limiting_center.y()
       << "],\"stop_room\":" << info.stopping_room << ",\"transits\":" << info.transit_count
       << ",\"stationary_releases\":" << info.stationary_releases
       << ",\"compact_passage\":" << int(info.compact_passage)
       << ",\"passage_reference\":" << info.passage_reference
       << ",\"supported_passage\":" << int(info.supported_passage)
       << ",\"flank_release\":" << int(info.flank_release)
       << ",\"partial_stop\":" << int(info.partial_stop)
       << ",\"route_replans\":" << info.local_avoidance_replans
       << ",\"heading_error\":" << info.heading_error;
  line << ",\"departure\":" << std::quoted(departure.reason)
       << ",\"departure_count\":" << departure.count
       << ",\"departure_allowed\":" << int(departure.permitted)
       << ",\"departure_dip_m\":" << departure.max_dip
       << ",\"departure_near\":" << departure.near_points;
  if (departure.near_points && std::isfinite(departure.min_gain))
    line << ",\"departure_min_gain\":" << departure.min_gain;
  if (info.solved && std::isfinite(info.stop_distance))
    line << ",\"stop_distance\":" << info.stop_distance;
  if (std::isfinite(info.rear_sweep)) line << ",\"rear_sweep\":" << info.rear_sweep;
  line << ",\"ref_speed\":[";
  for (int i=0;i<info.ref_us.size();++i) {
    if (i) line << ',';
    line << info.ref_us(i);
  }
  line << ']';
  writeXY("plan",info.opt_s);
  writeXY("ref",info.ref_s);
  writeXY("controls",info.opt_u);
  writeXY("nrmp",info.nrmp_points);
  static const bool trace_fits=std::getenv("NEUPAN_TRACK_TRACE")!=nullptr;
  if (trace_fits) {
    const auto& route=planner.localRoute();
    const auto i=planner.localSegment(),end=planner.connectorEnd();
    line << ",\"progress\":[" << i << ',' << end << ',' << route.size() << "],\"knots\":[";
    bool initial=true;
    for (size_t k=i;k<route.size();++k) {
      if (k>i+2 && k!=end && k+3<route.size()) continue;
      if (!initial) line << ',';
      line << '[' << k << ',' << route[k].x() << ',' << route[k].y() << ']';
      initial=false;
    }
    line << ']';
    // Optional diagnostic, recorded after all planning and timing. Include
    // quiet fits as well as the moving subset drawn by the replay.
    line << ",\"fits\":[";
    bool separated=false;
    if (!info.arrive && info.opt_s.cols()) {
      for (const auto& s:planner.obstaclePrediction().surfaces) {
        if (separated) line << ',';
        line << '[' << s.track_id << ',' << s.center.x() << ',' << s.center.y()
             << ',' << s.radius << ',' << int(s.moved) << ',' << s.quiet_time << ','
             << s.velocity.norm() << ',' << s.observed_velocity.norm()
             << ',' << s.growth.norm() << ']';
        separated=true;
      }
    }
    line << ']';
  }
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
