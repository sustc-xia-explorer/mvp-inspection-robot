/*
 * neupan_cpp: C++ port of the NeuPAN planner.
 *
 * Ported from NeuPAN (https://github.com/hanruihua/NeuPAN),
 * Copyright (c) 2025 Ruihua Han <hanrh@connect.hku.hk>.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version. See <https://www.gnu.org/licenses/>.
 */

#pragma once

#include <memory>
#include <stdexcept>
#include <optional>
#include <string>
#include <limits>

#include "neupan/initial_path.hpp"
#include "neupan/feedback_fit.hpp"
#include "neupan/dynamic_prediction.hpp"
#include "neupan/pan.hpp"
#include "neupan/robot.hpp"
#include "neupan/types.hpp"

namespace neupan {
class HeldDeparture;

// Top-level planner API, port of neupan/neupan.py.
class NeuPANPlanner {
 public:
  struct Config {
    int receding = 10;
    double step_time = 0.1;
    double control_period = 0.;  // nominal feedback grid, zero infers it from observed ticks
    double ref_speed = 4.0;
    double collision_threshold = 0.1;
    // Optional cross-check for drifting scan registration. The two clock
    // fields describe observations and never change their timestamps.
    double odometry_gate=0., odometry_age_s=0., feedback_sample_s=0.;
    bool use_map_pose=false;
    double goal_deceleration=0., goal_response_s=0.;
    bool feedback_stop_interpolation=false;
    bool feedback_cut_fit=false;  // fit ambiguous yaw cutoffs from measured motion and past requests
    double feedback_fit_weight=0.;  // blend the fitted interval into normal wheel integration
    double feedback_turn_blend=0.;
    // Observation model only. Rising/falling speed and curvature latencies.
    Vec3 feedback_response_s=Vec3::Zero();
    // False is only for replaying the unmodified upstream numerical reference.
    // YAML/runtime deployment always uses the bounded policy.
    bool enforce_command_acceleration = true;

    // Omni uses [speed m/s, world travel angle rad], as Python NeuPAN.
    Kinematics kinematics = Kinematics::Diff;
    bool periodic_direction = false;
    Vec2 max_speed{8.0, 1.0};
    Vec2 max_acce{8.0, 3.0};
    double length = 1.6;
    double width = 2.0;
    double wheelbase = 0.0;
    DualAckermannLimits dual;
    DynamicPredictionOptions dynamic_avoidance;

    InitialPath::Options ipath;
    PAN::Options pan;
    NRMPParams adjust;

    std::string dune_checkpoint;  // NPTF .bin model path
  };

  explicit NeuPANPlanner(const Config& config);

  // Throws on self-contradictory parameters that would degrade silently.
  static void validate(const Config& config);

  // Loads the upstream-compatible YAML (planner.yaml). `dune_checkpoint`
  // must point to an exported .bin model; the value can also be overridden
  // by the second argument.
  static NeuPANPlanner fromYaml(const std::string& yaml_path,
                                const std::string& checkpoint_override = "",
                                double forward_speed_limit = 0.0);

  struct Info {
    Vec3 planning_pose=Vec3::Zero();
    double feedback_weight=0.;
    double terminal_duration=0.;  // optional timing curve, s
    bool open_corner=false;       // a tangent arc was inserted on this tick
    bool cautious_corner=false;   // a return could reach the exit while turning
    double group_offset=0.;       // signed displacement selected on this tick
    double longitudinal_slew=0.;  // active NRMP weight, not an output limiter
    Vec2 limiting_center=Vec2::Zero();
    double stopping_room=0.;
    int transit_count=0;
    int stationary_releases=0;
    bool compact_passage=false;
    bool meeting_join=false;
    double passage_reference=0.;
    bool supported_passage=false;
    bool flank_release=false;
    bool partial_stop=false;
    double control_interval_s=0.;
    int feedback_grid_samples=0;
    bool steering_estimate_valid=false,steering_estimate_held=false;
    bool steering_aligning=false,steering_synced=false,steering_rolling_sync=false;
    Vec2 steering_angles=Vec2::Zero(),steering_band=Vec2::Zero();
    bool arrive = false;
    double goal_speed_cap=-1.;
    double approach_cap = 0.;
    bool stop = false;
    bool braking = false;
    Vec2 raw_action = Vec2::Zero();  // requested action before the output guard
    // False: the action is a nominal with no avoidance; act on it only briefly.
    bool solved = false;
    int solver_status = -1;
    double min_distance = 0.0;  // Unmodified DUNE stage-0 value.
    double stop_distance = 0.0;
    double rear_sweep = std::numeric_limits<double>::infinity();
    double rear_closing_speed = 0.;
    int rear_separating_points = 0;
    Mat3X opt_s;        // MPC trajectory
    Mat2X opt_u;        // internal controls: diff [v,w], omni [v,world angle]
    Vec ref_us;
    Mat3X ref_s;        // reference states
    Mat2X dune_points;  // visualization: points fed to DUNE
    Mat2X nrmp_points;  // visualization: closest points in NRMP
    std::string motion_phase = "tracking";
    double heading_error = 0.;
    bool rotation_clearance_known = false;
    bool jerk_boundary_recovery = false;
    bool local_avoidance_active = false;
    bool local_avoidance_blocked = false;
    int local_avoidance_replans = 0;
    std::string local_avoidance_reason="clear",local_avoidance_strategy="none";
    int local_search_attempts=0,local_search_expanded=0,local_search_bounds_rejected=0;
    double local_route_heading_error=0.;
    int dynamic_tracks=0,dynamic_route_points=0;
    int crossing_clear_frames=0;
    bool crossing_conflict=false,yielding_stopped=false;
    bool observing=false,bypassing=false,oncoming=false;
    double observation_gap=-1.,observation_limit=0.;
    double solved_zero_seconds=0., seed_heading=0.;
    double passage_offset=0.,passage_speed_limit=0.;
    double passage_side_clearance=0.,passage_margin=0.;
  };

  // state: (3,1) x,y,theta; points: (2,N) global frame (N may be 0).
  // Diff action: [v,w]. Omni action: [vx,vy] in the world/planning frame.
  // The offline bridge supplies a review only after a proximity stop.
  Vec2 forward(const Vec3& state, const Mat2X& points, Info& info,
               HeldDeparture* review=nullptr);

  void reset(bool reset_command = true);
  // An actuator/bridge may apply less than requested. Feed that command back
  // so the next QP first step uses the actual execution history.
  // Same units as forward(): diff [v,w], omni WORLD-frame [vx,vy].
  void setAppliedCommand(const Vec2& command, double feedback_interval = 0.0);
  // Physical velocity is an observation, not the previous commanded input.
  // Dual-Ackermann command slew uses issued commands; stopping uses this
  // signed measured motion. The ROS adapter separately checks its health.
  void setMeasuredMotion(const Vec2& motion);
  void resetCommandHistory();
  const Vec2& measuredMotion() const { return measured_motion_; }
  void setCommandInterval(double seconds);
  void setObstacleTimestamp(double seconds) { obstacle_stamp_=seconds; }
  void setScanAge(double seconds) { scan_age_=seconds; }
  // Only the upstream Python-equivalence replay needs an injected iterate.
  void setCurVelArray(const Mat2X& u) {
    if (isDualAckermann()) throw std::logic_error("external warm starts disabled");
    cur_vel_array_ = u;
  }
  void updateInitialPathFromGoal(const Vec3& start, const Vec3& goal) {
    ipath_.updateInitialPathFromGoal(start, goal);
    clearDualPath();
  }
  void setWaypoints(const std::vector<Vec3>& wps) {
    ipath_.setIpathWithWaypoints(wps);
    clearDualPath();
  }
  void setInitialPath(std::vector<InitialPath::PathPoint> path) {
    ipath_.setInitialPath(std::move(path));
    clearDualPath();
  }
  // Replan without a cold start: keeps progress and the nominal, unlike reset.
  void replaceInitialPath(std::vector<InitialPath::PathPoint> path,
                          const Vec3& state) {
    ipath_.replaceInitialPath(std::move(path), state);
    clearDualPath();
  }
  double collisionThreshold() const { return cfg_.collision_threshold; }
  const Config& config() const { return cfg_; }
  const DynamicPrediction::Output& obstaclePrediction() const { return dynamic_prediction_.lastOutput(); }
  bool isOmni() const { return cfg_.kinematics == Kinematics::Omni; }
  bool isDualAckermann() const { return cfg_.kinematics == Kinematics::DualAckermann; }
  // Kept for old ROS/simulator clients. No signal enables stationary turning.
  void setRotationClearanceKnown(bool) {}
  const Vec2& appliedControl() const { return last_command_; }
  const std::vector<Vec2>& localRoute() const { return dual_route_; }
  size_t localSegment() const { return ipath_.point_index_; }
  size_t connectorEnd() const { return 0; }

  InitialPath& ipath() { return ipath_; }
  PAN& pan() { return pan_; }
  const Robot& robot() const { return robot_; }

 private:
  Config cfg_;
  Robot robot_;
  InitialPath ipath_;
  PAN pan_;
  DynamicPrediction dynamic_prediction_;
  double solved_zero_seconds_=0., scan_age_=0.;
  double obstacle_stamp_=std::numeric_limits<double>::quiet_NaN(),dynamic_clock_=0.;
  Mat2X cur_vel_array_;  // (2, T)
  Vec2 last_command_ = Vec2::Zero();  // internal polar control for omni
  Vec2 previous_applied_ = Vec2::Zero(), applied_acceleration_ = Vec2::Zero();
  Vec2 measured_motion_ = Vec2::Zero(), issued_acceleration_ = Vec2::Zero();
  bool measured_motion_mode_ = false;
  std::optional<Vec3> wheel_pose_;
  Vec2 wheel_motion_=Vec2::Zero(), previous_wheel_motion_=Vec2::Zero();
  double earlier_yaw_rate_=0.;
  int wheel_sample_count_=0;
  Vec2 feedback_accel_=Vec2::Zero(), prior_input_=Vec2::Zero(), older_input_=Vec2::Zero();
  FeedbackAngles feedback_angles_;
  Vec2 cut_accel_=Vec2::Zero();
  int previous_grid_=0;
  double control_interval_=0.;
  double observerCurvature() const {return cfg_.use_map_pose ? cfg_.dual.rollingCurvature() : 0.;}
  Vec2 interpolateFeedback(double dt,int samples,const Vec2& issued);
  Vec3 consistentPose(const Vec3& reported,Info&);
  double command_dt_ = 0.0;
  Vec2 emitCommand(const Vec2& requested, Info& info);
  void normalizeDirection();

  std::vector<Vec2> dual_route_;  // display only, immutable until PATH/REPATH
  bool braking_at_goal_=false;
  int stationary_goal_samples_=0;
  bool invalid_start_=false;
  void clearDualPath() {
    wheel_pose_.reset();
    solved_zero_seconds_=0.;
    braking_at_goal_=false;
    stationary_goal_samples_=0;
    invalid_start_=false;
    dual_route_.clear();
  }
};
}  // namespace neupan
