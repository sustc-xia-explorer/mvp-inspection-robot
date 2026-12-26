// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include "neupan/types.hpp"
#include "neupan/clipped_face.hpp"

namespace neupan {
struct DynamicPredictionOptions {
  bool enabled=false;

  bool nrmp_primary=true;
  bool useMotionHistory() const { return nrmp_primary; }
  double stationary_confirm=0.;
  double cluster_distance=.12, max_cluster_radius=.45;
  double moving_speed=.12, max_speed=1.0, velocity_alpha=.6;
  double moving_hold=1.2, replan_interval=.2;
  double history_horizon=.9;
  // Velocity regression baseline for well-conditioned arcs. Zero retains
  // the original history length used for motion classification.
  double velocity_window=0.;
  double coast_duration=0.;  // retain a lost moving arc for future stages only (s)
  double acceleration_preview=0.; // optional forecast of speed growth (s)
  double static_match_distance=.01;
  double clipped_face_tolerance=0.; // m, normal residual of a partly occluded background strip
  bool corner_witness=false; // require both sides of the same world corner in a common scan
  bool fragment_witness=false; // support a straight fragment after a measured silhouette split
  bool aperture_witness=false; // require two stable foreground edges around a changing strip
  bool surface_reacquisition=false; // check reach of raw hits across a gap and a change of representation
  double arc_consistency=0.; // m, require bidirectional support before discounting radius drift
  int confirmation_frames=3;
  int min_motion_points=4;  // required hits for motion, not DUNE
};

// Only observed world-frame points enter this tracker. No obstacle identities,
// true velocities, motion bounds or future simulator positions are accepted.
class DynamicPrediction {
 public:
  struct Surface {
    Vec2 center, velocity;
    double radius, quiet_time;
    bool moved;
    // Additional speed in the leading PAN hypothesis for this same arc.
    Vec2 growth = Vec2::Zero();
    Vec2 observed_velocity = Vec2::Zero();
    std::size_t track_id = 0;
    Vec2 innovation=Vec2::Zero();
    double observation_span=0.; // accepted world-frame history, seconds
    Vec2 trend=Vec2::Zero(); // estimated recent change of world velocity
  };
  struct OccludedArc {
    Vec2 center, velocity;
    double radius;
    std::size_t track_id=0;
  };
  struct Output {
    std::vector<OccludedArc> occluded;
    std::vector<Surface> surfaces;
    Mat2X velocities, speed_growth;
    std::vector<Vec2> moving_centers;
    int moving_tracks=0;
  };
  explicit DynamicPrediction(const DynamicPredictionOptions& options={}):options_(options) {}
  const Output& update(const Mat2X& points,double stamp,const Vec2* observer=nullptr);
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
    // Exponential statistics of the observed velocity. The residual is
    // signed so that leading and trailing hypotheses share an axis.
    Vec2 mean_flow=Vec2::Zero(),innovation=Vec2::Zero();
    double flow_stamp=-1.;
    // Short baseline for slow motion below the single-scan noise floor.
    std::deque<std::pair<double,Mat2X>> surfaces;
    edge_detail::Aperture aperture;
  };
  DynamicPredictionOptions options_;
  std::vector<Track> tracks_;
  std::size_t next_id_=0;
  double last_stamp_=-1.;
  Mat2X last_points_;
  Output output_;
};

} // namespace neupan
