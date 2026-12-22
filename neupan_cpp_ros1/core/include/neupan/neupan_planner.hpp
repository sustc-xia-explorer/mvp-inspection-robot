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
#include <optional>
#include <string>
#include <limits>

#include "neupan/initial_path.hpp"
#include "neupan/local_avoidance.hpp"
#include "neupan/dynamic_prediction.hpp"
#include "neupan/pan.hpp"
#include "neupan/robot.hpp"
#include "neupan/types.hpp"

namespace neupan {

// Top-level planner API, port of neupan/neupan.py.
class NeuPANPlanner {
 public:
  struct Config {
    int receding = 10;
    double step_time = 0.1;
    double ref_speed = 4.0;
    double collision_threshold = 0.1;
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
    LocalAvoidanceOptions local_avoidance;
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
    bool arrive = false;
    double approach_cap = 0.;
    bool stop = false;
    bool braking = false;
    Vec2 raw_action = Vec2::Zero();  // requested action before the output guard
    // False: the action is a nominal with no avoidance; act on it only briefly.
    bool solved = false;
    int solver_status = -1;
    double min_distance = 0.0;
    Mat3X opt_s;        // MPC trajectory
    Mat2X opt_u;        // internal controls: diff [v,w], omni [v,world angle]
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
  Vec2 forward(const Vec3& state, const Mat2X& points, Info& info);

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
  void setReferenceSpeed(double speed) { ref_speed_ = speed; }
  // Override the internal nominal control sequence (testing / bridging).
  void setCurVelArray(const Mat2X& u) { cur_vel_array_ = u; }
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
  // Only an external observed-free-space/map check may grant this. A front
  // scan alone cannot certify the rear corners of a rotating rectangle.
  void setRotationClearanceKnown(bool known) { rotation_clearance_known_=known; }
  const Vec2& appliedControl() const { return last_command_; }
  // Committed dual-Ackermann route, including any local-avoidance detour.
  const std::vector<Vec2>& localRoute() const { return dual_route_; }

  InitialPath& ipath() { return ipath_; }
  PAN& pan() { return pan_; }
  const Robot& robot() const { return robot_; }

 private:
  Config cfg_;
  Robot robot_;
  InitialPath ipath_;
  PAN pan_;
  DynamicPrediction dynamic_prediction_;
  CrossingGuard crossing_guard_;
  double approach_cap_=0.;  // computed from this scan only
  Passage passage_;
  double passage_stamp_=-1.,passage_hold_distance_=0.;
  int passage_clear_=0;
  PassingBay bay_;
  double bay_wait_=0.,bay_clear_=0.;
  std::optional<Vec2> passing_center_;
  struct LaneAnchor { Vec2 center; double offset; size_t segment; };
  std::optional<LaneAnchor> next_anchor_,rear_anchor_;
  std::size_t stopped_turn_track_=0;
  std::vector<std::size_t> yielding_tracks_;
  bool encounter_waited_=false;  // telemetry only
  bool bay_approach_=false;
  bool recovering_=false;
  double solved_zero_seconds_=0., scan_age_=0.;
  double obstacle_stamp_=std::numeric_limits<double>::quiet_NaN(),dynamic_clock_=0.;
  double ref_speed_;
  Mat2X cur_vel_array_;  // (2, T)
  Vec2 last_command_ = Vec2::Zero();  // internal polar control for omni
  Vec2 previous_applied_ = Vec2::Zero(), applied_acceleration_ = Vec2::Zero();
  Vec2 measured_motion_ = Vec2::Zero(), issued_acceleration_ = Vec2::Zero();
  bool measured_motion_mode_ = false;
  double command_dt_ = 0.0;
  Vec2 emitCommand(const Vec2& requested, Info& info);
  void normalizeDirection();
  InitialPath::NomRef dualReference(const Vec3& state);
  struct LaneCurve {
    Vec2 origin,forward;
    double s0,y0,s1,y1,s2;
    Vec2 shift(const Vec2&) const;
  };
  void driveReference(const Vec3&, InitialPath::NomRef&, const Vec2& target,
                      double desired, const Vec2& lane_shift, const LaneCurve* curve=nullptr) const;
  void encounterReference(const Vec3&, const Mat2X&, const DynamicPrediction::Output&,
                          InitialPath::NomRef&, Info&);
  enum class DualPhase { Drive, BrakeToTurn, Spin, BrakeToDrive, AwaitCoverage };
  DualPhase dual_phase_=DualPhase::Drive;
  std::vector<Vec2> dual_route_;
  std::vector<Vec2> original_dual_route_;
  size_t original_dual_segment_=0;
  size_t dual_segment_=0;
  bool dual_corner_pending_=false, rotation_clearance_known_=false;
  double dual_target_yaw_=0., dual_heading_error_=0.;
  bool local_avoidance_active_=false;
  int local_avoidance_side_=0,local_avoidance_replans_=0;
  double local_retry_elapsed_=.5;
  int local_original_clear_samples_=0;
  bool local_waiting_=false;
  LocalDetour last_local_search_;
  const char* dualPhaseName() const;
  void clearDualPath() {
    passing_center_.reset();encounter_waited_=false;
    next_anchor_.reset();rear_anchor_.reset();
    stopped_turn_track_=0;
    yielding_tracks_.clear();pan_.nrmp().clearEncounter();
    passage_={};passage_stamp_=-1.;passage_hold_distance_=0.;passage_clear_=0;
    crossing_guard_.reset();recovering_=false;solved_zero_seconds_=0.;
    bay_={};bay_wait_=bay_clear_=0.;bay_approach_=false;
    dual_route_.clear();dual_segment_=0;dual_corner_pending_=false;dual_phase_=DualPhase::Drive;
    original_dual_route_.clear();original_dual_segment_=0;
    local_avoidance_active_=false;local_avoidance_side_=0;local_avoidance_replans_=0;
    local_retry_elapsed_=.5;local_waiting_=false;last_local_search_=LocalDetour{};
    local_original_clear_samples_=0;
  }
};

}  // namespace neupan
