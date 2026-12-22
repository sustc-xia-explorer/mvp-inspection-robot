// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <deque>
#include <vector>
#include "neupan/types.hpp"

namespace neupan {
struct DynamicPredictionOptions {
  bool enabled=false;
  // Separate the distance for soft observation from the stopping envelope.
  bool adaptive_yield=false;
  // Sensor flow for PAN without the crossing/approach and corridor policies.
  bool nrmp_primary=false;
  // Set false to benchmark the optimizer without static route recovery.
  bool nrmp_static_recovery=true;
  bool encounter_prediction=false;
  double encounter_margin=.24, pause_memory=2.6, passage_bias=0.;
  double passage_route_weight=0.;  // prefer returning to the route between observed static arcs
  double passage_return=0.;  // m to smoothly rejoin after an observed static pass, zero disables
  bool continuous_crossings=false;  // avoid a stop between intersecting streams
  double wide_arc_reserve=0.;  // turn reserve in m for a broad moving surface
  double wide_arc_padding=0.;  // extra future separation for an observed broad arc (m)
  double stopped_turn_delay=0.;  // s of solved standstill before a measured-clear tangent turn
  double crossing_commit_time=0.;  // s of forward motion before a lateral pass
  double open_pass_after=0.;  // observed stillness in a clear passing area (s)
  double turn_reserve=0.;  // space to turn past a crossing that ends in a stop
  bool useMotionHistory() const { return adaptive_yield || nrmp_primary; }
  double cluster_distance=.12, max_cluster_radius=.45;
  double moving_speed=.12, max_speed=1.0, velocity_alpha=.6;
  double horizon=1.0, uncertainty=.12, uncertainty_growth=.25;
  double moving_hold=1.2, replan_interval=.2;
  double preview_distance=8.0, maximum_offset=2.2;
  double history_horizon=.9;
  // Velocity regression baseline for well-conditioned arcs. Zero retains
  // the original history length used for motion classification.
  double velocity_window=0.;
  double coast_duration=0.;  // retain a lost moving arc for future stages only (s)
  double crossing_entry_preview=0.;  // leading motion hypothesis for approaching transverse arcs (s)
  double acceleration_preview=0.; // optional forecast of speed growth (s)
  double static_match_distance=.01;
  int confirmation_frames=3;
  int min_motion_points=4;  // required hits for motion, not DUNE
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
  struct Surface {
    Vec2 center, velocity;
    double radius, quiet_time;
    bool moved;
    // Additional speed in the leading PAN hypothesis for this same arc.
    Vec2 growth = Vec2::Zero();
    Vec2 observed_velocity = Vec2::Zero();
    std::size_t track_id = 0;
  };
  struct OccludedArc {
    Vec2 center, velocity;
    double radius;
    std::size_t track_id=0;
  };
  struct Output {
    std::vector<OccludedArc> occluded;
    std::vector<Surface> surfaces;
    Mat2X velocities, route_points, speed_growth;
    std::vector<Vec2> moving_centers;
    std::vector<Flow> flows;
    int moving_tracks=0;
  };
  explicit DynamicPrediction(const DynamicPredictionOptions& options={}):options_(options) {}
  const Output& update(const Mat2X& points,double stamp);
  const Output& lastOutput() const {return output_;}
  void reset() {tracks_.clear();last_stamp_=-1.;last_points_.resize(2,0);output_=Output{};}
 private:
  struct Track {
    std::size_t id = 0;
    Vec2 center=Vec2::Zero(),velocity=Vec2::Zero();
    Vec2 direction=Vec2::Zero();
    double last_seen=0.,moving_until=-1.,stationary_since=0.;
    int moving_samples=0,slow_samples=0;
    bool observed_motion=false,stationary=false;
    std::deque<std::pair<double,Vec2>> history;
    Mat2X observed_points;
    std::deque<std::pair<double,Vec2>> arc_centers;
    double arc_radius=0.,arc_precision=0.;
    double last_motion=-1.;
    // Short baseline for slow motion below the single-scan noise floor.
    std::deque<std::pair<double,Mat2X>> surfaces;
  };
  DynamicPredictionOptions options_;
  std::vector<Track> tracks_;
  std::size_t next_id_=0;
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
              const Vec2* segment_start=nullptr,const Vec2* segment_end=nullptr,
              double measured_speed=0.);
  const Mat2X& routePoints() const { return route_points_; }
  bool waiting() const { return waiting_; }
  bool conflict() const { return conflict_; }
  bool yieldingStopped() const { return yielding_stopped_; }
  bool observing() const { return observing_; }
  bool bypassing() const { return bypassing_; }
  int preferredSide() const { return bypassing_ ? preferred_side_ : 0; }
  const Vec2& sideShift() const { return side_shift_; }
  bool oncoming() const { return oncoming_; }
  double forwardGap() const { return forward_gap_; }
  int clearFrames() const { return clear_frames_; }
  void reset() { *this=CrossingGuard{}; }
 private:
  Mat2X route_points_;
  bool waiting_=false,conflict_=false,yielding_stopped_=false;
  bool observing_=false,bypassing_=false,oncoming_=false;
  Vec2 side_shift_=Vec2::Zero();
  double shift_until_=-1.,paused_since_=-1.;
  double forward_gap_=-1.;
  Vec2 bypass_center_=Vec2::Zero(),bypass_axis_=Vec2::Zero();
  int preferred_side_=0;
  int clear_frames_=0;
  double last_stamp_=-1.;
};
} // namespace neupan
