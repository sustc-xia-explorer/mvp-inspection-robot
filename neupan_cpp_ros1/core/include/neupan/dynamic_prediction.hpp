// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <deque>
#include <vector>
#include "neupan/types.hpp"

namespace neupan {
struct DynamicPredictionOptions {
  bool enabled=false;
  double cluster_distance=.12, max_cluster_radius=.45;
  double moving_speed=.12, max_speed=1.0, velocity_alpha=.6;
  double horizon=1.0, uncertainty=.12, uncertainty_growth=.25;
  double moving_hold=1.2, replan_interval=.2;
  double preview_distance=8.0, maximum_offset=2.2;
  double history_horizon=.9;
  double static_match_distance=.01;
  int confirmation_frames=3;
  // Opt-in time-based yielding. A zero horizon retains the spatial sweep.
  double crossing_horizon=0.;
  int release_frames=2;
  // Extra lateral space for a separately observed oncoming lane. Zero disables it.
  double oncoming_side_buffer=0.;
  // Opt-in: require position evidence before switching a crossing to a detour.
  double stationary_confirm=0.,observation_speed=.12,observation_distance=2.;
  // Extra stillness evidence only after braking for an imminent crossing.
  double close_yield_hold=0.;
};

// Only observed world-frame points enter this tracker. No obstacle identities,
// true velocities, motion bounds or future simulator positions are accepted.
class DynamicPrediction {
 public:
  struct Flow {
    Vec2 velocity, direction;
    std::vector<int> returns;
    int buffer_begin, buffer_end;
    bool stationary=false;
    double stationary_seconds=0.;
  };
  struct Output {
    Mat2X velocities, route_points;
    std::vector<Vec2> moving_centers;
    std::vector<Flow> flows;
    int moving_tracks=0;
  };
  explicit DynamicPrediction(const DynamicPredictionOptions& options={}):options_(options) {}
  const Output& update(const Mat2X& points,double stamp);
  void reset() {tracks_.clear();last_stamp_=-1.;last_points_.resize(2,0);output_=Output{};}
 private:
  struct Track {
    Vec2 center=Vec2::Zero(),velocity=Vec2::Zero();
    Vec2 direction=Vec2::Zero();
    double last_seen=0.,moving_until=-1.,stationary_since=0.;
    int moving_samples=0,slow_samples=0;
    bool observed_motion=false,stationary=false;
    std::deque<std::pair<double,Vec2>> history;
    Mat2X observed_points;
    // Short baseline for slow motion below the single-scan noise floor.
    std::deque<std::pair<double,Mat2X>> surfaces;
  };
  DynamicPredictionOptions options_;
  std::vector<Track> tracks_;
  double last_stamp_=-1.;
  Mat2X last_points_;
  Output output_;
};

// Separate a crossing in time from the spatial search for a static detour.
// The original returns and velocities are always passed to PAN.
class CrossingGuard {
 public:
  void update(const DynamicPrediction::Output& prediction, double stamp,
              const Vec3& pose, double length, double width, double margin,
              double approach_speed, double stop_distance,
              const DynamicPredictionOptions& options,
              const Vec2* segment_start=nullptr,const Vec2* segment_end=nullptr);
  const Mat2X& routePoints() const { return route_points_; }
  bool waiting() const { return waiting_; }
  bool conflict() const { return conflict_; }
  bool yieldingStopped() const { return yielding_stopped_; }
  bool observing() const { return observing_; }
  bool bypassing() const { return bypassing_; }
  bool oncoming() const { return oncoming_; }
  double forwardGap() const { return forward_gap_; }
  int clearFrames() const { return clear_frames_; }
  void reset() { *this=CrossingGuard{}; }
 private:
  Mat2X route_points_;
  bool waiting_=false,conflict_=false,yielding_stopped_=false;
  bool observing_=false,bypassing_=false,oncoming_=false;
  double forward_gap_=-1.;
  Vec2 bypass_center_=Vec2::Zero(),bypass_axis_=Vec2::Zero();
  int clear_frames_=0;
  double last_stamp_=-1.;
};
} // namespace neupan
