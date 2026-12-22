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

#include "neupan/neupan_planner.hpp"
#include "neupan/command_limiter.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <cmath>
#include <limits>

namespace neupan {

namespace {

Robot makeRobot(const NeuPANPlanner::Config& c) {
  Robot r=Robot::rectangle(c.kinematics, c.receding, c.step_time, c.max_speed,
                              c.max_acce, c.length, c.width, c.wheelbase);
  r.dual=c.dual;return r;
}

// cfg_ is the first member, so this runs before the robot and the blocks.
const NeuPANPlanner::Config& validated(const NeuPANPlanner::Config& c) {
  NeuPANPlanner::validate(c);
  return c;
}

// Bound approach speed so a reaction interval and a jerk ramp fit before
// deceleration to terminal speed. A zero distance never raises the target.
double approachSpeed(double distance,double terminal,const DualAckermannLimits& d,double dt) {
  const double a=d.braking_acceleration;
  const double reserve=a*(d.reaction_time+dt+a/d.command_linear_jerk);
  return std::max(terminal,std::sqrt(reserve*reserve+terminal*terminal+
                                   2.*a*std::max(0.,distance))-reserve);
}

// A crossing pedestrian who pauses between posts can resume into a
// just-started detour. Allow one vehicle transit time for re-observation
// only when the measured side gaps cannot fit the passing footprint.
// This expires even for a permanently stationary track.
bool pausedInsideGate(const Vec3& pose,const Mat2X& points,
                      const DynamicPrediction::Output& prediction,
                      const NeuPANPlanner::Config& cfg) {
  const Vec2 f(std::cos(pose.z()),std::sin(pose.z())),side(-f.y(),f.x());
  const double margin=cfg.collision_threshold+cfg.local_avoidance.replan_margin;
  const double transit=(cfg.length+2.*margin)/cfg.local_avoidance.passage_speed;
  for (const auto& flow:prediction.flows) {
    if (!flow.stationary || flow.stationary_seconds>=transit ||
        std::abs(flow.direction.dot(side))<=std::abs(flow.direction.dot(f)) ||
        flow.returns.empty()) continue;
    double front=std::numeric_limits<double>::infinity(),lo=front,hi=-front;
    for (int i:flow.returns) {
      const Vec2 q=points.col(i)-pose.head<2>();
      front=std::min(front,q.dot(f));
      lo=std::min(lo,q.dot(side));hi=std::max(hi,q.dot(side));
    }
    if (front<=0. || front>cfg.dynamic_avoidance.observation_distance+.5*cfg.length ||
        lo>.5*cfg.width+margin || hi<-.5*cfg.width-margin) continue;
    double left=0.,right=0.;
    for (int i=0;i<points.cols();++i) {
      const Vec2 q=points.col(i)-pose.head<2>();
      const double x=q.dot(f),y=q.dot(side);
      if (x<=.5*cfg.length || x>=front || front-x>cfg.length+2.*margin ||
          std::abs(y)<.5*cfg.width+margin ||
          prediction.velocities.col(i).norm()>=cfg.dynamic_avoidance.moving_speed) continue;
      if (y>hi && y-hi<cfg.width+2.*margin) left=x;
      if (y<lo && lo-y<cfg.width+2.*margin) right=x;
      if (left>0. && right>0. && std::abs(left-right)<cfg.length) return true;
    }
  }
  return false;
}

}  // namespace

void NeuPANPlanner::validate(const Config& c) {
  const auto fail = [](const std::string& what) {
    throw std::runtime_error("neupan config: " + what);
  };
  const NRMPParams& a = c.adjust;

  if (c.receding < 1 || !std::isfinite(c.step_time) || c.step_time <= 0.0)
    fail("receding must be >= 1 and step_time > 0");
  if (!c.max_speed.allFinite() || !c.max_acce.allFinite() ||
      (c.max_speed.array() <= 0).any() || (c.max_acce.array() <= 0).any())
    fail("max_speed and max_acce must be finite and positive");
  if (!a.control_change_weight.allFinite() || (a.control_change_weight.array() < 0).any())
    fail("control_change_weight must be finite and nonnegative");
  if (c.periodic_direction && (c.kinematics != Kinematics::Omni || c.max_speed(1) < 2.*std::acos(-1.)-1e-8))
    fail("periodic_direction requires omni and an angle bound of at least 2*pi");
  if (!std::isfinite(c.ipath.turn_rate) || c.ipath.turn_rate < 0.0 ||
      !std::isfinite(c.ipath.turn_window) || c.ipath.turn_window <= 0.0 ||
      !std::isfinite(c.ipath.reference_acceleration) || c.ipath.reference_acceleration <= 0.0 ||
      !std::isfinite(c.ipath.minimum_turn_speed) || c.ipath.minimum_turn_speed <= 0.0)
    fail("invalid turn speed envelope parameters");
  if (c.ipath.turn_rate > 0.0 && (!c.ipath.arc_length_sampling || c.kinematics != Kinematics::Omni))
    fail("turn_rate requires omni and arc_length_sampling");

  if (c.kinematics==Kinematics::DualAckermann) {
    const auto& d=c.dual;
    for (double v:{d.axle_distance,d.track_width,d.wheel_radius,d.steering_limit,
                   d.rolling_steering_limit,d.steering_rate,d.wheel_speed_limit,
                   d.heading_enter,d.heading_exit,d.lookahead,d.corner_angle,
                   d.corner_stop_distance,d.corner_handover_distance,d.linear_jerk,d.angular_jerk,
                   d.command_linear_jerk,d.command_angular_jerk,d.braking_acceleration})
      if (!std::isfinite(v) || v<=0.) fail("invalid dual_ackermann dimension/limit");
    if (!std::isfinite(d.reaction_time) || d.reaction_time<0. || d.braking_acceleration>c.max_acce(0))
      fail("invalid dual_ackermann stopping envelope");
    if (!std::isfinite(d.reference_linear_jerk) || d.reference_linear_jerk<0. ||
        d.reference_linear_jerk>d.command_linear_jerk)
      fail("invalid reference_linear_jerk");
    if (!std::isfinite(d.reference_forward_acceleration) || d.reference_forward_acceleration<0. ||
        d.reference_forward_acceleration>c.max_acce.x() ||
        (d.reference_forward_acceleration>0. && (!d.curvature_reference ||
         !(c.dynamic_avoidance.adaptive_yield || c.dynamic_avoidance.nrmp_primary))))
      fail("invalid reference_forward_acceleration");
    if (d.preview_speed && !(d.continuous_turns && d.curvature_reference && c.local_avoidance.enabled &&
          c.dynamic_avoidance.enabled && (c.dynamic_avoidance.nrmp_primary ||
          (c.local_avoidance.passage_width>0. && c.dynamic_avoidance.crossing_horizon>0. &&
           c.dynamic_avoidance.observation_distance>0.))))
      fail("preview_speed requires continuous curvature guidance with NRMP or passage/crossing observation");
    if (std::abs(c.wheelbase)>1e-12) fail("dual_ackermann uses centered footprint: robot.wheelbase must be 0; set dual_ackermann.axle_distance");
    if (d.steering_limit>=std::acos(-1.)/2. || d.rolling_steering_limit>=d.steering_limit ||
        d.steering_limit<std::atan2(d.axle_distance,d.track_width) ||
        d.heading_exit>=d.heading_enter ||
        d.heading_enter>=(d.continuous_turns ? std::acos(-1.) : std::acos(-1.)/2.) ||
        d.corner_angle>std::acos(-1.) ||
        d.corner_handover_distance<d.corner_stop_distance || d.corner_handover_distance>=d.lookahead)
      fail("invalid dual_ackermann steering or heading hysteresis");
  }

  if (a.d_min < 0.0)
    fail("d_min is negative (" + std::to_string(a.d_min) +
         "); a negative clearance lets the plan penetrate obstacles");

  if (a.d_max < a.d_min)
    fail("d_max (" + std::to_string(a.d_max) + ") is below d_min (" +
         std::to_string(a.d_min) + "), leaving the clearance box empty");

  // Shipped as d = 0 with eta = 15 for a whole season, silently.
  if (a.eta > 0.0 && a.d_max <= 0.0)
    fail("eta > 0 rewards clearance but d_max is " + std::to_string(a.d_max) +
         "; the clearance variable is pinned to zero and avoidance has no "
         "gradient (upstream uses d_min 0.1, d_max 1.0)");

  if (c.collision_threshold <= 0.0)
    fail("collision_threshold is " + std::to_string(c.collision_threshold) +
         "; stop would then require min_distance < 0, i.e. the footprint "
         "already overlapping, which is unrecoverable");
  if (c.local_avoidance.enabled) {
    const auto& l=c.local_avoidance;
    if (c.kinematics!=Kinematics::DualAckermann || !c.dual.continuous_turns || !c.dual.curvature_reference)
      fail("local_avoidance requires continuous dual_ackermann curvature guidance");
    for (double v:{l.preview_distance,l.clearance_margin,l.maximum_offset,l.sample_spacing,l.replan_margin})
      if (!std::isfinite(v) || v<=0.) fail("invalid local_avoidance parameter");
    if (!std::isfinite(l.fine_offset_step) ||
        (l.fine_offset_step!=0. && (l.fine_offset_step<.02 || l.fine_offset_step>.15)))
      fail("fine_offset_step must be zero or in [0.02,0.15] m");
    if (!std::isfinite(l.passing_standoff) || (l.passing_standoff!=0. &&
        (!c.dynamic_avoidance.enabled || l.passing_standoff<2.*c.length ||
         l.passing_standoff>l.preview_distance-c.length)))
      fail("passing_standoff must leave room to turn and requires dynamic tracking");
    if (!std::isfinite(l.passage_width) || l.passage_width<0. ||
        (l.passage_width>0. && (!c.dynamic_avoidance.enabled || l.passing_standoff>0. ||
         l.passage_width<=c.width+2.*c.collision_threshold || l.passage_width>l.preview_distance ||
         !std::isfinite(l.passage_speed) || l.passage_speed<=0. || l.passage_speed>c.ref_speed ||
         !std::isfinite(l.passage_max_offset) || l.passage_max_offset<=0. || l.passage_max_offset>l.maximum_offset ||
         !std::isfinite(l.passage_min_margin) || l.passage_min_margin<0. || l.passage_min_margin>l.replan_margin)))
      fail("invalid passage dimensions, speed, margins or conflicting passing policies");
    if (!std::isfinite(l.min_cruise_speed) || l.min_cruise_speed<0. ||
        l.min_cruise_speed>c.ref_speed ||
        (l.passage_width>0. && l.min_cruise_speed>l.passage_speed))
      fail("min_cruise_speed must fit the reference and passage speed limits");
    if (l.sample_spacing>.1 || l.sample_spacing<.01 || l.preview_distance<1. ||
        l.preview_distance>8. || l.maximum_offset<.3 || l.maximum_offset>l.preview_distance || l.replan_margin>l.clearance_margin)
      fail("invalid local_avoidance sampling/preview/margins");
  }
  const auto& policy=c.dynamic_avoidance;
  if (!std::isfinite(a.encounter_weight) || a.encounter_weight<0. ||
      policy.encounter_prediction!=(a.encounter_weight>0.) ||
      (policy.encounter_prediction && (!policy.nrmp_primary ||
        !std::isfinite(policy.encounter_margin) || policy.encounter_margin<c.collision_threshold ||
        !std::isfinite(policy.open_pass_after) || policy.open_pass_after<0. ||
        policy.open_pass_after>policy.pause_memory ||
        (policy.open_pass_after>0. && policy.open_pass_after<policy.stationary_confirm) ||
        !std::isfinite(policy.turn_reserve) || policy.turn_reserve<0. ||
        !std::isfinite(policy.pause_memory) || policy.pause_memory<=0. ||
        !std::isfinite(policy.passage_bias) || policy.passage_bias<0.)))
    fail("invalid NRMP encounter prediction configuration");
  if (!std::isfinite(policy.passage_route_weight) || policy.passage_route_weight<0. ||
      (policy.passage_route_weight>0. && (!policy.encounter_prediction || policy.passage_bias<=0.)))
    fail("invalid passage_route_weight");
  if (!std::isfinite(policy.passage_return) || policy.passage_return<0. ||
      (policy.passage_return>0. && (!policy.encounter_prediction || policy.passage_bias<=0. ||
       !c.dual.curvature_reference || !c.dual.continuous_turns ||
       policy.passage_return<c.dual.lookahead || policy.passage_return>policy.preview_distance)))
    fail("invalid passage_return");
  if (!std::isfinite(policy.wide_arc_reserve) || policy.wide_arc_reserve<0. ||
      policy.wide_arc_reserve>policy.preview_distance ||
      !std::isfinite(policy.wide_arc_padding) || policy.wide_arc_padding<0. ||
      policy.wide_arc_padding>c.length ||
      ((policy.continuous_crossings || policy.wide_arc_reserve>0. || policy.wide_arc_padding>0.) &&
       !policy.encounter_prediction))
    fail("invalid encounter lane options");
  if (!std::isfinite(policy.stopped_turn_delay) || policy.stopped_turn_delay<0. ||
      (policy.stopped_turn_delay>0. && (!policy.encounter_prediction ||
        policy.stopped_turn_delay<policy.stationary_confirm)))
    fail("invalid stopped_turn_delay");
  if (!std::isfinite(policy.crossing_commit_time) || policy.crossing_commit_time<0. ||
      policy.crossing_commit_time>c.receding*c.step_time ||
      (policy.crossing_commit_time>0. && !policy.encounter_prediction))
    fail("invalid crossing_commit_time");
  if (!std::isfinite(policy.coast_duration) || policy.coast_duration<0. || policy.coast_duration>.6 ||
      (policy.coast_duration>0. && !policy.encounter_prediction))
    fail("invalid motion coast duration");
  if (!std::isfinite(policy.crossing_entry_preview) || policy.crossing_entry_preview<0. ||
      policy.crossing_entry_preview>c.receding*c.step_time ||
      (policy.crossing_entry_preview>0. && (!policy.encounter_prediction || !(policy.acceleration_preview>0.))))
    fail("invalid crossing_entry_preview");
  if (!std::isfinite(policy.acceleration_preview) || policy.acceleration_preview<0. ||
      policy.acceleration_preview>c.receding*c.step_time ||
      (policy.acceleration_preview>0. && (!policy.nrmp_primary || c.pan.flow_time_band<=0.)))
    fail("invalid acceleration_preview for point flow");
  if (!std::isfinite(c.pan.flow_time_band) || c.pan.flow_time_band<0. || c.pan.flow_time_band>.6 ||
      !std::isfinite(c.pan.seed_heading) || c.pan.seed_heading<0. || c.pan.seed_heading>1.5 ||
      !std::isfinite(policy.velocity_window) || policy.velocity_window<0. || policy.velocity_window>policy.history_horizon ||
      (!policy.nrmp_primary && (c.pan.compensate_scan_age || c.pan.flow_time_band>0. ||
                                c.pan.seed_heading>0. || policy.velocity_window>0.)))
    fail("invalid NRMP motion prediction or initialization options");
  if (policy.nrmp_primary && (!policy.enabled || !c.enforce_command_acceleration ||
      policy.adaptive_yield || policy.crossing_horizon!=0. || policy.close_yield_hold!=0. ||
      c.local_avoidance.passage_width!=0. || c.local_avoidance.passing_standoff!=0. ||
      c.local_avoidance.min_cruise_speed!=0. || policy.stationary_confirm<=0.))
    fail("nrmp_primary requires motion tracking and command limits without external yield, passage or cruise floor");
  if (c.dynamic_avoidance.adaptive_yield &&
      (!c.dual.preview_speed || !c.dynamic_avoidance.enabled ||
       c.dynamic_avoidance.stationary_confirm<=0. ||
       c.dynamic_avoidance.observation_speed<c.local_avoidance.min_cruise_speed))
    fail("adaptive_yield requires preview_speed, tracked observation and a feasible cruise floor");
  if (c.dynamic_avoidance.enabled) {
    const auto& d=c.dynamic_avoidance;
    if (!c.local_avoidance.enabled || c.kinematics!=Kinematics::DualAckermann)
      fail("dynamic_avoidance requires dual_ackermann local_avoidance");
    for (double v:{d.cluster_distance,d.max_cluster_radius,d.moving_speed,d.max_speed,d.velocity_alpha,
                   d.horizon,d.uncertainty,d.uncertainty_growth,d.moving_hold,d.replan_interval,
                   d.preview_distance,d.maximum_offset,d.history_horizon,d.static_match_distance})
      if (!std::isfinite(v) || v<=0.) fail("invalid dynamic_avoidance parameter");
    if (!std::isfinite(d.close_yield_hold) || d.close_yield_hold<0. ||
        (d.close_yield_hold>0. && d.stationary_confirm<=0.) ||
        !std::isfinite(d.stationary_confirm) || d.stationary_confirm<0. ||
        (d.stationary_confirm>0. && (d.stationary_confirm<.4 || d.stationary_confirm>d.history_horizon)) ||
        (!d.nrmp_primary && d.stationary_confirm>0. && (d.crossing_horizon<=0. ||
         !std::isfinite(d.observation_speed) || d.observation_speed<.10 ||
         d.observation_speed>c.ref_speed || !std::isfinite(d.observation_distance) ||
         d.observation_distance<=c.collision_threshold || d.observation_distance>d.preview_distance)))
      fail("invalid dynamic observation timing, range or speed");
    if (d.velocity_alpha>1. || d.horizon>2. || d.max_speed>2. || d.replan_interval<.1 ||
        !std::isfinite(d.crossing_horizon) || d.crossing_horizon<0. || d.crossing_horizon>3. ||
        !std::isfinite(d.oncoming_side_buffer) || d.oncoming_side_buffer<0. ||
        d.oncoming_side_buffer>d.uncertainty ||
        d.release_frames<2 || d.release_frames>10 ||
        d.preview_distance>8. || d.maximum_offset>d.preview_distance || d.history_horizon>2. ||
        d.static_match_distance>d.cluster_distance || d.min_motion_points<4 || d.min_motion_points>64 ||
        d.confirmation_frames<2 || d.confirmation_frames>10)
      fail("dynamic_avoidance alpha/horizon/speed/replan bounds");
  }
}

NeuPANPlanner::NeuPANPlanner(const Config& config)
    : cfg_(validated(config)),
      robot_(makeRobot(config)),
      ipath_(robot_, config.ref_speed, config.ipath),
      pan_(robot_, config.dune_checkpoint, config.adjust, config.pan),
      dynamic_prediction_(config.dynamic_avoidance),
      ref_speed_(config.ref_speed),
      cur_vel_array_(Mat2X::Zero(2, config.receding)) {}

NeuPANPlanner NeuPANPlanner::fromYaml(const std::string& yaml_path,
                                      const std::string& checkpoint_override,
                                      double forward_speed_limit) {
  const YAML::Node y = YAML::LoadFile(yaml_path);
  Config c;

  c.receding = y["receding"].as<int>(c.receding);
  c.step_time = y["step_time"].as<double>(c.step_time);
  c.ref_speed = y["ref_speed"].as<double>(c.ref_speed);
  c.collision_threshold =
      y["collision_threshold"].as<double>(c.collision_threshold);

  if (const auto r = y["robot"]) {
    c.kinematics = parseKinematics(r["kinematics"].as<std::string>("diff"));
    c.periodic_direction = r["periodic_direction"].as<bool>(false);
    if (r["max_speed"]) {
      const auto v = r["max_speed"].as<std::vector<double>>();
      c.max_speed = Vec2(v.at(0), v.at(1));
    }
    if (r["max_acce"]) {
      const auto v = r["max_acce"].as<std::vector<double>>();
      c.max_acce = Vec2(v.at(0), v.at(1));
    }
    c.length = r["length"].as<double>(c.length);
    c.width = r["width"].as<double>(c.width);
    c.wheelbase = r["wheelbase"].as<double>(0.0);
  }

  if (const auto ip = y["ipath"]) {
    const auto style = ip["curve_style"].as<std::string>("line");
    if (style != "line")
      throw std::runtime_error("neupan_cpp currently supports only the "
                               "'line' curve_style (got '" + style + "')");
    if (ip["waypoints"])
      for (const auto& w : ip["waypoints"]) {
        const auto v = w.as<std::vector<double>>();
        c.ipath.waypoints.emplace_back(v.at(0), v.at(1), v.at(2));
      }
    c.ipath.loop = ip["loop"].as<bool>(false);
    c.ipath.interval = ip["interval"].as<double>(-1.0);
    c.ipath.arrive_threshold =
        ip["arrive_threshold"].as<double>(c.ipath.arrive_threshold);
    c.ipath.close_threshold =
        ip["close_threshold"].as<double>(c.ipath.close_threshold);
    c.ipath.ind_range = ip["ind_range"].as<int>(c.ipath.ind_range);
    c.ipath.arrive_index_threshold =
        ip["arrive_index_threshold"].as<int>(c.ipath.arrive_index_threshold);
    c.ipath.arc_length_sampling = ip["arc_length_sampling"].as<bool>(false);
    c.ipath.turn_rate = ip["turn_rate"].as<double>(0.0);
    c.ipath.turn_window = ip["turn_window"].as<double>(0.16);
    c.ipath.reference_acceleration = ip["reference_acceleration"].as<double>(0.10);
    c.ipath.minimum_turn_speed = ip["minimum_turn_speed"].as<double>(0.035);
  }

  if (const auto d=y["dual_ackermann"]) {
    c.dual.continuous_turns=d["continuous_turns"].as<bool>(false);
    c.dual.curvature_reference=d["curvature_reference"].as<bool>(false);
    c.dual.preview_speed=d["preview_speed"].as<bool>(false);
    auto& l=c.dual;
#define DUAL_VALUE(field) l.field=d[#field].as<double>(l.field)
    DUAL_VALUE(axle_distance);DUAL_VALUE(track_width);DUAL_VALUE(wheel_radius);
    DUAL_VALUE(steering_limit);DUAL_VALUE(rolling_steering_limit);DUAL_VALUE(steering_rate);
    DUAL_VALUE(wheel_speed_limit);DUAL_VALUE(heading_enter);DUAL_VALUE(heading_exit);
    DUAL_VALUE(lookahead);DUAL_VALUE(corner_angle);DUAL_VALUE(corner_stop_distance);
    DUAL_VALUE(corner_handover_distance);
    DUAL_VALUE(braking_acceleration);DUAL_VALUE(reaction_time);
    DUAL_VALUE(linear_jerk);DUAL_VALUE(angular_jerk);
    DUAL_VALUE(command_linear_jerk);DUAL_VALUE(command_angular_jerk);
    DUAL_VALUE(reference_linear_jerk);DUAL_VALUE(reference_forward_acceleration);
#undef DUAL_VALUE
  }

  if (const auto a = y["local_avoidance"]) {
    c.local_avoidance.enabled=a["enabled"].as<bool>(false);
    c.local_avoidance.preview_distance=a["preview_distance"].as<double>(5.);
    c.local_avoidance.clearance_margin=a["clearance_margin"].as<double>(.16);
    c.local_avoidance.replan_margin=a["replan_margin"].as<double>(.04);
    c.local_avoidance.maximum_offset=a["maximum_offset"].as<double>(1.6);
    c.local_avoidance.sample_spacing=a["sample_spacing"].as<double>(.05);
    c.local_avoidance.fine_offset_step=a["fine_offset_step"].as<double>(0.);
    c.local_avoidance.passing_standoff=a["passing_standoff"].as<double>(0.);
    c.local_avoidance.passage_width=a["passage_width"].as<double>(0.);
    c.local_avoidance.passage_speed=a["passage_speed"].as<double>(.10);
    c.local_avoidance.passage_max_offset=a["passage_max_offset"].as<double>(.42);
    c.local_avoidance.passage_min_margin=a["passage_min_margin"].as<double>(.02);
    c.local_avoidance.min_cruise_speed=a["min_cruise_speed"].as<double>(0.);
  }

  if (const auto p = y["pan"]) {
    c.pan.iter_num = p["iter_num"].as<int>(c.pan.iter_num);
    c.pan.compensate_scan_age=p["compensate_scan_age"].as<bool>(false);
    c.pan.flush_denormals = p["flush_denormals"].as<bool>(false);
    c.pan.flow_time_band=p["flow_time_band"].as<double>(0.);
    c.pan.seed_heading=p["seed_heading"].as<double>(0.);
    c.pan.dune_max_num = p["dune_max_num"].as<int>(c.pan.dune_max_num);
    c.pan.iter_threshold = p["iter_threshold"].as<double>(c.pan.iter_threshold);
    c.adjust.max_num = p["nrmp_max_num"].as<int>(c.adjust.max_num);
    c.dune_checkpoint = p["dune_checkpoint"].as<std::string>("");
  }

  if (const auto d=y["dynamic_avoidance"]) {
    auto& l=c.dynamic_avoidance;l.enabled=d["enabled"].as<bool>(false);
#define DYNAMIC_VALUE(field) l.field=d[#field].as<double>(l.field)
    DYNAMIC_VALUE(cluster_distance);DYNAMIC_VALUE(max_cluster_radius);
    DYNAMIC_VALUE(moving_speed);DYNAMIC_VALUE(max_speed);DYNAMIC_VALUE(velocity_alpha);
    DYNAMIC_VALUE(horizon);DYNAMIC_VALUE(uncertainty);DYNAMIC_VALUE(uncertainty_growth);
    DYNAMIC_VALUE(moving_hold);DYNAMIC_VALUE(replan_interval);
    DYNAMIC_VALUE(preview_distance);DYNAMIC_VALUE(maximum_offset);
    DYNAMIC_VALUE(history_horizon);DYNAMIC_VALUE(velocity_window);DYNAMIC_VALUE(crossing_entry_preview);DYNAMIC_VALUE(acceleration_preview);DYNAMIC_VALUE(coast_duration);
    DYNAMIC_VALUE(static_match_distance);
    DYNAMIC_VALUE(crossing_commit_time);
    DYNAMIC_VALUE(open_pass_after);DYNAMIC_VALUE(turn_reserve);DYNAMIC_VALUE(encounter_margin);DYNAMIC_VALUE(pause_memory);DYNAMIC_VALUE(passage_bias);
    DYNAMIC_VALUE(crossing_horizon);DYNAMIC_VALUE(oncoming_side_buffer);
    DYNAMIC_VALUE(close_yield_hold);
    DYNAMIC_VALUE(stationary_confirm);DYNAMIC_VALUE(observation_speed);
    DYNAMIC_VALUE(observation_distance);
    l.adaptive_yield=d["adaptive_yield"].as<bool>(false);
    l.nrmp_primary=d["nrmp_primary"].as<bool>(false);
    DYNAMIC_VALUE(passage_route_weight);DYNAMIC_VALUE(passage_return);
    l.continuous_crossings=d["continuous_crossings"].as<bool>(false);
    DYNAMIC_VALUE(wide_arc_reserve);DYNAMIC_VALUE(wide_arc_padding);
    DYNAMIC_VALUE(stopped_turn_delay);
    l.nrmp_static_recovery=d["nrmp_static_recovery"].as<bool>(true);
    l.release_frames=d["release_frames"].as<int>(l.release_frames);
    l.min_motion_points=d["min_motion_points"].as<int>(l.min_motion_points);
    l.confirmation_frames=d["confirmation_frames"].as<int>(l.confirmation_frames);
#undef DYNAMIC_VALUE
  }

  if (const auto a = y["adjust"]) {
    if (a["q_s"]) {
      if (a["q_s"].IsSequence()) {
        const auto v = a["q_s"].as<std::vector<double>>();
        c.adjust.q_s = Vec3(v.at(0), v.at(1), v.at(2));
      } else {
        c.adjust.q_s = Vec3::Constant(a["q_s"].as<double>());
      }
    }
    c.adjust.p_u = a["p_u"].as<double>(c.adjust.p_u);
    c.adjust.encounter_weight = a["encounter_weight"].as<double>(0.);
    c.dynamic_avoidance.encounter_prediction = c.adjust.encounter_weight>0.;
    c.adjust.eta = a["eta"].as<double>(c.adjust.eta);
    c.adjust.d_max = a["d_max"].as<double>(c.adjust.d_max);
    c.adjust.d_min = a["d_min"].as<double>(c.adjust.d_min);
    c.adjust.ro_obs = a["ro_obs"].as<double>(c.adjust.ro_obs);
    c.adjust.bk = a["bk"].as<double>(c.adjust.bk);
    c.adjust.yaw_rate_weight = a["yaw_rate_weight"].as<double>(c.adjust.yaw_rate_weight);
    c.adjust.adaptive_rho_ratio = a["adaptive_rho_ratio"].as<double>(0.);
    c.adjust.check_jerk_horizon = a["check_jerk_horizon"].as<bool>(false);
    c.adjust.check_next_tick = a["check_next_tick"].as<bool>(c.adjust.check_next_tick);
    c.adjust.compact_qp = a["compact_qp"].as<bool>(c.adjust.compact_qp);
    c.adjust.relative_state_qp = a["relative_state_qp"].as<bool>(false);
    c.adjust.solver_eps = a["solver_eps"].as<double>(c.adjust.solver_eps);
    if (a["acceleration_change_weight"]) {
      const auto w = a["acceleration_change_weight"].as<std::vector<double>>();
      if (w.size()!=2) throw std::invalid_argument("acceleration_change_weight requires two values");
      c.adjust.acceleration_change_weight = Vec2(w[0],w[1]);
    }
    if (a["control_change_weight"]) {
      const auto v = a["control_change_weight"].as<std::vector<double>>();
      c.adjust.control_change_weight = Vec2(v.at(0),v.at(1));
    }
  }

  if (!checkpoint_override.empty()) c.dune_checkpoint = checkpoint_override;
  if (c.dune_checkpoint.empty())
    throw std::runtime_error("neupan_cpp: dune_checkpoint (.bin) is required");

  if (!std::isfinite(forward_speed_limit) || forward_speed_limit<0.)
    throw std::runtime_error("invalid forward_speed_limit");
  if (c.kinematics==Kinematics::DualAckermann && forward_speed_limit>0.) {
    c.max_speed(0)=std::min(c.max_speed(0),forward_speed_limit);
    c.ref_speed=std::min(c.ref_speed,c.max_speed(0));
  }
  return NeuPANPlanner(c);
}

Vec2 NeuPANPlanner::forward(const Vec3& state, const Mat2X& points,
                            Info& info) {
  info = Info{};

  if (ipath_.checkArrive(state)) {
    const Vec2 action = emitCommand(robot_.stoppingControl(last_command_), info);
    info.arrive = action.cwiseAbs().maxCoeff() < 1e-10;
    info.braking = !info.arrive;
    return action;
  }

  dynamic_clock_+=command_dt_>0. ? command_dt_ : cfg_.step_time;
  const double stamp=std::isfinite(obstacle_stamp_) ? obstacle_stamp_ : dynamic_clock_;
  const auto& prediction=dynamic_prediction_.update(points,stamp);
  const auto& dynamic=cfg_.dynamic_avoidance;
  const bool yield_enabled=dynamic.enabled && !dynamic.nrmp_primary && dynamic.crossing_horizon>0.;
  const bool monitor_stall=yield_enabled || dynamic.nrmp_primary;
  const Vec2& executed=measured_motion_mode_ ? measured_motion_ : last_command_;
  if (yield_enabled) {
    // Use the unthrottled approach speed throughout the stop. Shrinking the
    // lookahead as velocity tends to zero would cause stop/start chatter.
    // For speed-adaptive yielding we can already have slowed at long range.
    // Project at least the restart speed throughout a stop. A distant
    // crossing that clears before the car arrives should not force a halt.
    const double floor=dynamic.adaptive_yield ? dynamic.observation_speed : cfg_.ref_speed;
    const double v=std::max({floor,executed(0),last_command_(0)});
    const double a=cfg_.dual.braking_acceleration;
    const double delay=cfg_.dual.reaction_time+cfg_.step_time+a/cfg_.dual.command_linear_jerk;
    // A rejoin connector also has its own segment indices, even when the
    // original detour flag has cleared. Never index the original with those.
    const size_t section=dual_route_==original_dual_route_ ? dual_segment_ : original_dual_segment_;
    const Vec2* segment=dynamic.stationary_confirm>0. && section+1<original_dual_route_.size()
        ? &original_dual_route_[section] : nullptr;
    crossing_guard_.update(prediction,stamp,state,cfg_.length,cfg_.width,
        cfg_.collision_threshold+cfg_.local_avoidance.replan_margin,
        v,v*delay+v*v/(2.*a),dynamic,segment,segment ? segment+1 : nullptr,executed.x());
    info.crossing_conflict=crossing_guard_.conflict();
    info.yielding_stopped=crossing_guard_.yieldingStopped();
    info.crossing_clear_frames=crossing_guard_.clearFrames();
    info.observing=crossing_guard_.observing();
    info.bypassing=crossing_guard_.bypassing();
    info.oncoming=crossing_guard_.oncoming();
    info.observation_gap=crossing_guard_.forwardGap();
    if (info.observing || info.bypassing)
      info.observation_limit=std::min(ref_speed_,dynamic.observation_speed);
  }
  const auto& route_points=yield_enabled ? crossing_guard_.routePoints() :
      (dynamic.enabled ? prediction.route_points : points);
  const bool moving=prediction.moving_tracks>0;
  auto local_options=cfg_.local_avoidance;
  bool moving_ahead=false;
  if (moving) {
    local_options.preview_distance=std::max(local_options.preview_distance,cfg_.dynamic_avoidance.preview_distance);
    local_options.maximum_offset=std::max(local_options.maximum_offset,cfg_.dynamic_avoidance.maximum_offset);
    const Vec2 forward(std::cos(state(2)),std::sin(state(2)));
    for (const auto& center:prediction.moving_centers)
      if ((center-state.head<2>()).dot(forward)>.05)
        moving_ahead=true;
  }
  info.dynamic_tracks=prediction.moving_tracks;
  info.dynamic_route_points=int(route_points.cols());

  if (dynamic.nrmp_primary) {
    // Curvature, steering and goal limits still shape the nominal route.
    // No obstacle-derived approach cap is applied before optimization.
    approach_cap_=ref_speed_;
  } else if (isDualAckermann() && cfg_.dual.preview_speed) {
    // Near the entrance to a blind aisle the pedestrian may not yet be
    // visible. Approach occupied side bands at passage speed, even when
    // there is no tracked pedestrian. Retain full collision checks below.
    approach_cap_=ref_speed_;
    const Vec2 f(std::cos(state.z()),std::sin(state.z())),side(-f.y(),f.x());
    const double edge=.5*cfg_.width+cfg_.collision_threshold+local_options.replan_margin;
    // A slow start across the lane is not yet a confirmed moving track.
    // Include lateral reach during confirmation, slew and approach. Avoid
    // using obstacle truth or assuming a stationary return cannot move.
    const double sense=cfg_.dual.reaction_time+dynamic.confirmation_frames*cfg_.step_time;
    const double reach=dynamic.max_speed*std::min(dynamic.crossing_horizon,
        sense+cfg_.ref_speed/(2.*cfg_.dual.braking_acceleration));
    const double cruise=local_options.passage_speed;
    // The basic stop envelope assumes zero initial acceleration. When
    // approaching an opening while still accelerating, also allow time to
    // unwind positive acceleration through the same command jerk limiter.
    const double positive_accel=std::max({0.,issued_acceleration_.x(),applied_acceleration_.x()});
    // Reserve the reaction travel at the current approach speed. Keep the
    // full slew allowance when close to cruise, even as acceleration tails
    // off. In an already slow section do not charge full cruise distance
    // over and over for every stationary return alongside the vehicle.
    const double current=std::max({cruise,executed.x(),last_command_.x()});
    // Account for acceleration already issued but still in transit through
    // the command and feedback pipeline. It cannot be revoked instantly.
    const double projected=current+positive_accel*cfg_.dual.reaction_time;
    const double approach=dynamic.adaptive_yield ?
        std::max(current,std::min(cfg_.ref_speed,projected)) : cfg_.ref_speed;
    const double fraction=std::clamp((approach-cruise)/std::max(.001,cfg_.ref_speed-cruise),0.,1.);
    const double unwind=dynamic.adaptive_yield ?
        std::clamp(positive_accel,fraction*cfg_.max_acce.x(),cfg_.max_acce.x())/
        cfg_.dual.command_linear_jerk : 0.;
    const double reserve=approach*(sense+unwind);
    // A continuous parallel wall cannot cross the aisle. Exempt only its
    // interior from the pre-emptive speed cap, keeping the leading edge (openings)
    // and every raw point for the collision, prediction and QP checks.
    std::vector<bool> interior(points.cols(),false);
    const auto lateralAt=[&](int i){return (points.col(i)-state.head<2>()).dot(side);};
    for (int begin=0;begin<points.cols();) {
      int end=begin;
      const double y=lateralAt(begin);
      if (std::abs(y)>edge+cfg_.width &&
          prediction.velocities.col(begin).norm()<dynamic.moving_speed) {
        while (end+1<points.cols() &&
               prediction.velocities.col(end+1).norm()<dynamic.moving_speed &&
               std::abs(lateralAt(end+1)-y)<=local_options.sample_spacing &&
               (points.col(end+1)-points.col(end)).norm()<.5*cfg_.width) ++end;
        if (std::abs((points.col(end)-points.col(begin)).dot(f))>=2.*cfg_.length) {
          for (int j=begin;j<=end;++j) {
            // The sensor field of view cuts a wall off at the rear. Only
            // the forward edge of a continuous run can hide new traffic.
            const int front=(points.col(end)-points.col(begin)).dot(f)>0. ? end : begin;
            if (j!=front) interior[j]=true;
          }
        }
      }
      begin=end+1;
    }
    for (int i=0;i<points.cols();++i) {
      if (interior[i]) continue;
      const Vec2 q=points.col(i)-state.head<2>();
      const double ahead=q.dot(f);
      const double lateral=std::abs(q.dot(side))-edge;
      if (ahead<-.5*cfg_.length || lateral>reach) continue;
      // Before motion has been confirmed, use the remaining side clearance
      // after the detection delay, without assigning a dynamic track.
      const double blind=dynamic.adaptive_yield ? dynamic.max_speed*sense : 0.;
      const double ratio=std::clamp((lateral-blind)/std::max(1e-6,reach-blind),0.,1.);
      const double target=cruise+(cfg_.ref_speed-cruise)*ratio*ratio;
      approach_cap_=std::min(approach_cap_,approachSpeed(ahead-.5*cfg_.length-
          cfg_.collision_threshold-reserve,target,cfg_.dual,cfg_.step_time));
    }
  }
  info.approach_cap=approach_cap_;
  InitialPath::NomRef nom = isDualAckermann() ? dualReference(state) :
      ipath_.generateNomRefState(state, cur_vel_array_, ref_speed_);

  bool local_blocked=false;
  const bool was_waiting=local_waiting_;
  const bool retry_stalled=monitor_stall && solved_zero_seconds_>=1.0 &&
      dual_phase_==DualPhase::Drive && !was_waiting && local_retry_elapsed_>=.5-1e-8;
  LocalDetour repair;
  const double dt=command_dt_>0. ? command_dt_ : cfg_.step_time;
  // Follow a single smooth, side-biased lane. A distant return on the
  // centreline is neither a request for a pull-over nor a static detour.
  if (local_options.enabled && local_options.passage_width>0. &&
      !local_avoidance_active_ && dual_phase_==DualPhase::Drive) {
    if (passage_.active() && passage_.ahead(state)<-passage_.span) {
      passage_={};passage_hold_distance_=0.;passage_clear_=0;
      dual_route_=original_dual_route_;dual_segment_=original_dual_segment_;
      nom=dualReference(state);
    }
    // Refresh the exit while approaching. Keep the committed side once
    // steering into the lane so a passing person cannot flip it each scan.
    const bool refresh=passage_.active() && passage_.ahead(state)>passage_.span;
    if (refresh || (!passage_.active() && dual_segment_+1<dual_route_.size() &&
                    dual_route_==original_dual_route_)) {
      const size_t i=refresh ? original_dual_segment_ : dual_segment_;
      auto next=findPassage(state,original_dual_route_[i],original_dual_route_[i+1],
          points,cfg_.length,cfg_.width,cfg_.collision_threshold,
          robot_.dual.rollingCurvature(),local_options);
      if (dynamic.adaptive_yield && !next.active()) {
        // A wider doorway normally needs no lane bias. If a centreline
        // return occupies its exit, settle to one side before entry rather
        // than committing to a late detour into a potential oncoming lane.
        // Both flanks, the chosen side and the occupied exit are measured.
        auto meeting=local_options;
        const double lane=.5*cfg_.width+cfg_.collision_threshold+local_options.replan_margin;
        meeting.passage_width=std::max(meeting.passage_width,
            2.*(lane+dynamic.max_cluster_radius+cfg_.collision_threshold));
        const auto opening=findPassage(state,original_dual_route_[i],original_dual_route_[i+1],
            points,cfg_.length,cfg_.width,cfg_.collision_threshold,
            robot_.dual.rollingCurvature(),meeting);
        if (opening.active()) {
          const Vec2 normal(-opening.axis.y(),opening.axis.x());
          int occupied=0;
          for (int k=0;k<points.cols();++k) {
            const Vec2 rel=points.col(k)-opening.center;
            const double along=rel.dot(opening.axis);
            if (along>0. && along<opening.span && std::abs(rel.dot(normal))<lane)
              ++occupied;
          }
          if (occupied>=dynamic.confirmation_frames) next=opening;
        }
      }
      if (next.active() && (!refresh || (next.center-passage_.center).norm()<cfg_.length)) {
        passage_=next;original_dual_segment_=i;
        dual_route_=passageRoute(passage_,original_dual_route_,i,
                                 local_options.sample_spacing,cfg_.length);
        dual_segment_=0;nom=dualReference(state);
      }
    }
  }
  if (passage_.active()) {
    info.passage_offset=passage_.offset;
    if (passage_.ahead(state)<=passage_.span)
      info.passage_speed_limit=std::min(ref_speed_,local_options.passage_speed);
    // Test the current footprint plus reaction/braking travel. Only inward
    // motion increases the stopping distance. An adjacent parallel pedestrian
    // outside the strip must not trigger a second, wide avoidance manoeuvre.
    const Vec2 forward(std::cos(state.z()),std::sin(state.z()));
    const Vec2 left(-forward.y(),forward.x());
    const double speed=std::max({executed(0),last_command_(0),local_options.passage_speed});
    const double decel=cfg_.dual.braking_acceleration;
    const double delay=cfg_.dual.reaction_time+cfg_.step_time+decel/cfg_.dual.command_linear_jerk;
    // Only the soft buffer contracts in tight space. Account for the
    // measured lateral offset and the projection of the yawed footprint.
    info.passage_side_clearance=passage_.sideClearance(state,cfg_.length,cfg_.width);
    const double room=std::clamp((info.passage_side_clearance-cfg_.collision_threshold)/cfg_.width,0.,1.);
    info.passage_margin=local_options.passage_min_margin+
        room*(local_options.replan_margin-local_options.passage_min_margin);
    const double margin=cfg_.collision_threshold+info.passage_margin;
    const double stop=.5*cfg_.length+margin+speed*delay+.5*speed*speed/decel;
    // The car enters diagonally then straightens along the committed lane.
    // A doorpost beyond both the current footprint and the lane boundary
    // can otherwise latch a purely straight restart test forever.
    const Vec2 normal(-passage_.axis.y(),passage_.axis.x());
    const double lateral=(state.head<2>()-passage_.center).dot(normal);
    const double half_span=.5*(cfg_.length*std::abs(forward.dot(normal))+
                                cfg_.width*std::abs(left.dot(normal)));
    const double immediate=.5*cfg_.length+margin+std::max(last_command_(0),executed(0))*
        (cfg_.dual.reaction_time+cfg_.step_time);
    double occupied=0.;
    for (int i=0;i<points.cols();++i) {
      const Vec2 rel=points.col(i)-state.head<2>();
      const double x=rel.dot(forward);
      if (x<0. || std::abs(rel.dot(left))>.5*cfg_.width+margin) continue;
      if (dynamic.adaptive_yield && x>immediate &&
          prediction.velocities.col(i).isZero(1e-8)) {
        const double y=(points.col(i)-passage_.center).dot(normal);
        const double sign=y<0. ? -1. : 1.;
        const double boundary=std::max(sign*lateral+half_span,
            .5*cfg_.width+std::max(0.,-sign*passage_.offset));
        // Only exclude an outside flank from the straight extrapolation.
        // PAN, proximity stop and measured obstacle constraints keep it.
        if (std::abs(y)>boundary+margin) continue;
      }
      const double closing=std::max(0.,-prediction.velocities.col(i).dot(forward));
      const double reach=stop+closing*(delay+speed/decel);
      if (x<=std::max(reach,passage_hold_distance_))
        occupied=std::max(occupied,reach);
    }
    if (stamp<passage_stamp_ || stamp-passage_stamp_>.4 || !points.cols()) passage_clear_=0;
    if (occupied>0.) {
      passage_hold_distance_=std::max(passage_hold_distance_,occupied);passage_clear_=0;
    } else if (passage_hold_distance_>0. && points.cols() && stamp>passage_stamp_+1e-7 &&
               ++passage_clear_>=dynamic.release_frames) {
      passage_hold_distance_=0.;passage_clear_=0;
    }
    passage_stamp_=stamp;
  }
  bool hold_bay=false;
  if (local_options.passing_standoff>0. && !local_avoidance_active_ &&
      dual_phase_==DualPhase::Drive && dual_segment_+1<dual_route_.size()) {
    auto bay=findPassingBay(state,dual_route_[dual_segment_+1],points,cfg_.length,
        cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),local_options);
    if (!bay.approach.empty() && (bay_.approach.empty() ||
        (bay_.opening-bay.opening).norm()>local_options.passing_standoff)) {
      bay_=std::move(bay);bay_approach_=true;bay_wait_=bay_clear_=0.;
      dual_route_=bay_.approach;dual_segment_=0;local_avoidance_side_=bay_.side;
      local_avoidance_active_=true;++local_avoidance_replans_;
      pan_.reset();nom=dualReference(state);
    }
  }
  if (bay_approach_) {
    // A single-file exit can look stationary until a person starts moving.
    // Keep the previous global goal, and reconsider it from the pull-over pose.
    const Vec2 offset=bay_.approach.back()-state.head<2>();
    const bool reached=offset.norm()<cfg_.ipath.arrive_threshold ||
        offset.dot(bay_.axis)<=cfg_.dual.corner_stop_distance;
    if (reached) {
      const Vec2 normal(-bay_.axis.y(),bay_.axis.x());
      bool occupied=false,closing=false;
      for (int i=0;i<points.cols();++i) {
        const Vec2 rel=points.col(i)-bay_.opening;
        if (std::abs(rel.dot(normal))>.5*cfg_.width+cfg_.collision_threshold ||
            rel.dot(bay_.axis)>local_options.passing_standoff+cfg_.length ||
            rel.dot(bay_.axis)<-local_options.passing_standoff-cfg_.length) continue;
        occupied=true;
        if (prediction.velocities.col(i).dot(bay_.axis)<-dynamic.moving_speed) closing=true;
      }
      bay_wait_=closing ? 0. : bay_wait_+dt;
      bay_clear_=occupied || !points.cols() ? 0. : bay_clear_+dt;
      // No indefinite right-of-way claim for an object that never moves.
      // After motion settles, a new collision-checked route is still required.
      hold_bay=bay_clear_<dynamic.replan_interval && bay_wait_<dynamic.moving_hold;
      if (!hold_bay) {
        bay_approach_=false;local_retry_elapsed_=.5;
        dual_route_=original_dual_route_;dual_segment_=original_dual_segment_;
        dual_phase_=DualPhase::Drive;dual_corner_pending_=false;
        pan_.reset();nom=dualReference(state);
      }
    }
  }
  const bool stale_detour_heading=local_avoidance_active_ &&
      (dual_phase_==DualPhase::BrakeToTurn || dual_phase_==DualPhase::AwaitCoverage);
  if (passage_.active() && passage_hold_distance_>0.) {
    local_blocked=local_waiting_=true;
    repair.reason="passage_braking_distance";repair.strategy="yield";
  } else if (hold_bay) {
    local_blocked=local_waiting_=true;
    repair.reason="passage_occupied";repair.strategy="yield";
  } else if (yield_enabled && crossing_guard_.waiting() && dual_phase_==DualPhase::Drive) {
    local_blocked=local_waiting_=true;
    repair.reason=info.yielding_stopped ? "close_crossing_pause" :
                  info.crossing_conflict ? "crossing_occupied" : "crossing_clearance_check";
    repair.strategy="yield";
    local_retry_elapsed_=.5;
  } else if (cfg_.dual.preview_speed && was_waiting && info.bypassing &&
             pausedInsideGate(state,points,prediction,cfg_)) {
    local_blocked=local_waiting_=true;
    repair.reason="paused_inside_gate";repair.strategy="yield";
  } else if (passage_.active() && !retry_stalled) {
    local_waiting_=false;
    local_retry_elapsed_+=dt;
    repair.strategy="passage_lane";
  } else if (dynamic.nrmp_primary && (!dynamic.nrmp_static_recovery || moving ||
             (!retry_stalled && !was_waiting && !local_avoidance_active_))) {
    // No proactive route changes. Only after a sustained solved standstill
    // without moving tracks may the static recovery search take over. Never
    // turn a moving track into a static detour, even during recovery.
    local_waiting_=false;
    local_retry_elapsed_+=dt;
  } else if (isDualAckermann() && cfg_.local_avoidance.enabled &&
      (dual_phase_==DualPhase::Drive || stale_detour_heading)) {
    if (retry_stalled) {
      // A solved zero command on a supposedly clear path can indicate a
      // mismatch between the replanning buffer and the optimizer's preferred
      // clearance. Recheck with the latter and reconnect from the actual pose.
      local_options.replan_margin=std::clamp(cfg_.adjust.d_max-cfg_.collision_threshold,
          local_options.replan_margin,local_options.clearance_margin);
      pan_.reset();cur_vel_array_.setZero();nom=dualReference(state);
    }
    local_retry_elapsed_+=command_dt_>0. ? command_dt_ : cfg_.step_time;
    const double retry_interval=moving ? cfg_.dynamic_avoidance.replan_interval : .5;
    const bool retry=!local_waiting_ || local_retry_elapsed_>=retry_interval-1e-8;
    const int preference=local_avoidance_active_ || !crossing_guard_.preferredSide()
        ? local_avoidance_side_ : crossing_guard_.preferredSide();
    auto trigger=local_options;
    if (!dynamic.nrmp_primary && cfg_.dual.preview_speed && !local_avoidance_active_ && !retry_stalled) {
      // Do not commit to a distant detour before observing oncoming motion.
      // A near obstruction still triggers a search over the FULL route window.
      const double v=std::max({cfg_.ref_speed,executed.x(),last_command_.x()});
      const double a=cfg_.dual.braking_acceleration;
      const double reaction=cfg_.dual.reaction_time+cfg_.step_time+a/cfg_.dual.command_linear_jerk;
      const double need=v*(reaction+dynamic.crossing_horizon)+v*v/(2.*a);
      // The distant observation zone does not enlarge the detour window.
      const double observe=dynamic.adaptive_yield ? need : dynamic.observation_distance;
      trigger.preview_distance=std::min(trigger.preview_distance,std::max(observe,need));
    }
    repair=proposeLocalDetour(state,dual_route_,dual_segment_,route_points,
        cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
        trigger,preference,false);
    if (bay_approach_ && !repair.blocked) repair.strategy="passing_bay";
    // Keep the original path immutable. Once a detour has served its purpose,
    // reconnect to it instead of recursively repairing an obsolete detour.
    // A newly confirmed blocker invalidates a small approach correction.
    // Search from the original reference before trying to rejoin across
    // the obstruction. Otherwise the rejoin can begin with a long straight
    // section and postpone steering even with a feasible smooth bow.
    const bool stopped_blocker=info.bypassing && repair.blocked;
    if (!bay_approach_ && !stopped_blocker &&
        (retry_stalled || (local_avoidance_active_ && !moving_ahead)) &&
        local_retry_elapsed_>=.5-1e-8) {
      const auto rejoin=reconnectLocalRoute(state,original_dual_route_,original_dual_segment_,route_points,
          cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
          local_options,robot_.dual.corner_angle,!repair.blocked);
      original_dual_segment_=rejoin.original_segment;
      if (rejoin.changed) {
        // A still-usable detour is released after two clear checks 0.5 s
        // apart. Once rejoined it is no longer "active", preventing repeated
        // rejoining of equally good references. A blocked detour retries now.
        ++local_original_clear_samples_;
        if (retry_stalled || repair.blocked || local_original_clear_samples_>=(moving ? 4 : 2)) repair=rejoin;
      } else local_original_clear_samples_=0;
      local_retry_elapsed_=0.;
    }
    if (!repair.changed && repair.blocked && retry) {
      // A moving reference must not accumulate bows around older bows. Seed
      // a fresh repair from the immutable global reference before recovering
      // the current detour. DUNE/NRMP still optimize every emitted command.
      // Do not spend the search budget twice on an identical segment.
      if ((moving || stopped_blocker) && !original_dual_route_.empty() &&
          (original_dual_segment_!=dual_segment_ || original_dual_route_!=dual_route_))
        repair=proposeLocalDetour(state,original_dual_route_,original_dual_segment_,route_points,
            cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
            local_options,preference,true);
      if (!repair.changed)
        repair=proposeLocalDetour(state,dual_route_,dual_segment_,route_points,
            cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
            local_options,preference,true);
      last_local_search_=repair;local_retry_elapsed_=0.;
    } else if (repair.blocked && !retry) {
      const double heading=repair.heading_error;
      repair=last_local_search_;repair.changed=false;repair.blocked=true;
      repair.heading_error=heading;repair.search_attempts=0;repair.expanded=0;
      repair.bounds_rejected=0;repair.strategy="retry_deferred";
    }
    if (repair.changed) {
      passage_={};passage_hold_distance_=0.;passage_clear_=0;
      bay_approach_=false;
      dual_route_=repair.route;dual_segment_=0;local_avoidance_side_=repair.side;
      local_avoidance_active_=repair.strategy!="original_quintic" && repair.strategy!="original_hybrid";
      ++local_avoidance_replans_;pan_.reset();local_retry_elapsed_=0.;
      local_original_clear_samples_=0;
      // An obsolete detour can point behind the vehicle and latch the turn
      // gate before repair is considered. A checked rolling connector from
      // the actual heading supersedes that obsolete request, not an actual
      // spin already in progress. No rotation-coverage permission is granted.
      dual_phase_=DualPhase::Drive;dual_corner_pending_=false;
      nom=dualReference(state);
    } else if (repair.blocked) {
      local_blocked=true;
    }
    local_waiting_=local_blocked;
  }
  if (local_blocked) {
    for (int t=0;t<nom.ref_s.cols();++t) nom.ref_s.col(t)=state;
    nom.ref_us.setZero();
    recovering_=false;
  } else if (monitor_stall && was_waiting && dual_phase_==DualPhase::Drive) {
    // Drop the stopped nominal once. Preserve issued commands, acceleration,
    // measured motion and all independent proximity protections.
    recovering_=true;pan_.reset();cur_vel_array_.setZero();nom=dualReference(state);
  } else if (recovering_ && executed(0)>=.05 && std::abs(dual_heading_error_)<=std::acos(-1.)/18.) {
    recovering_=false;
  }

  if (dynamic.encounter_prediction)
    encounterReference(state,points,prediction,nom,info);
  const auto* extra=dynamic.coast_duration>0. ? &prediction.occluded : nullptr;
  std::vector<DynamicPrediction::OccludedArc> envelopes;
  if (dynamic.wide_arc_padding>0.) {
    // The visible silhouette of a broad arc can move out of the scanner's
    // view during a close pass. Add the fitted disc at future stages only.
    // Current hard-stop geometry is always the measured laser cloud.
    const double reach=(cfg_.max_speed.x()+dynamic.max_speed)*(scan_age_+robot_.T*robot_.dt);
    for (const auto& surface:prediction.surfaces) {
      // The additional broad-motion reserve is unnecessary on a
      // re-observed stationary arc that has just required an in-place
      // reorientation. Retain all laser returns and the real margins.
      if (dual_phase_!=DualPhase::Drive && surface.track_id==stopped_turn_track_ && surface.velocity.isZero() &&
          surface.quiet_time>=dynamic.stationary_confirm) continue;
      const double scale=std::clamp((2.*surface.radius-cfg_.length)/cfg_.width,0.,1.);
      const double expanded=surface.radius+scale*dynamic.wide_arc_padding;
      if (scale<=0. || (surface.center-state.head<2>()).norm()>reach+expanded+cfg_.length) continue;
      if (envelopes.empty() && extra) envelopes=*extra;
      envelopes.push_back({surface.center,surface.velocity,expanded,surface.track_id});
    }
    if (!envelopes.empty()) extra=&envelopes;
  }
  const PAN::Output out =
      pan_.forward(nom.nom_s, nom.nom_u, nom.ref_s, nom.ref_us, points,
          cfg_.enforce_command_acceleration ? &last_command_ : nullptr,
          command_dt_ > 0 ? command_dt_ : cfg_.step_time,
          isDualAckermann() ? (measured_motion_mode_ ? &issued_acceleration_ : &applied_acceleration_) : nullptr,
          cfg_.dynamic_avoidance.enabled ? &prediction.velocities : nullptr,scan_age_,
          dynamic.acceleration_preview>0. ? &prediction.speed_growth : nullptr,
          extra);

  cur_vel_array_ = out.opt_u;

  info.seed_heading=out.seed_heading;
  info.solved = out.solved;
  info.solver_status = out.solver_status;
  info.min_distance = out.min_distance;
  info.opt_s = out.opt_s;
  info.opt_u = out.opt_u;
  info.ref_s = nom.ref_s;
  info.dune_points = out.dune_points;
  info.nrmp_points = out.nrmp_points;
  if (isDualAckermann()) {
    info.motion_phase=dualPhaseName();info.heading_error=dual_heading_error_;
    info.rotation_clearance_known=rotation_clearance_known_;
    info.jerk_boundary_recovery=pan_.nrmp().jerkBoundaryRecovery();
    info.local_avoidance_active=local_avoidance_active_;
    info.local_avoidance_blocked=local_blocked;
    info.local_avoidance_replans=local_avoidance_replans_;
    if (!dynamic.encounter_prediction || (!info.crossing_conflict && info.passage_offset==0.)) {
      info.local_avoidance_reason=repair.reason;
      info.local_avoidance_strategy=repair.strategy;
    }
    if (dynamic.encounter_prediction && info.crossing_conflict && out.solved &&
        std::abs(executed.x())<.02 && std::abs(out.opt_u(0,0))<.02) {
      // This is diagnostic only. The QP chooses the first control.
      info.motion_phase="nrmp_waiting";
      info.local_avoidance_blocked=true;
      encounter_waited_=true;
    } else if (dynamic.encounter_prediction && dual_phase_==DualPhase::Drive && out.solved) {
      if (info.passage_offset!=0.) {
        info.motion_phase="nrmp_passing";
        encounter_waited_=false;
      } else if (encounter_waited_) {
        info.motion_phase="nrmp_recovering";
        if (executed.x()>=.05 && std::abs(dual_heading_error_)<=std::acos(-1.)/18.)
          encounter_waited_=false;
      } else if (info.crossing_conflict) {
        info.motion_phase="nrmp_observing";
      }
    }
    info.local_search_attempts=repair.search_attempts;info.local_search_expanded=repair.expanded;
    info.local_search_bounds_rejected=repair.bounds_rejected;
    info.local_route_heading_error=repair.heading_error;
    if (local_blocked) info.motion_phase="local_avoidance_waiting";
    if (local_blocked) info.braking=true;
    if (recovering_ && dual_phase_==DualPhase::Drive)
      info.motion_phase="local_avoidance_recovering";
    if (monitor_stall) {
      const bool stuck=out.solved && out.min_distance>=cfg_.collision_threshold &&
          !local_blocked && dual_phase_==DualPhase::Drive &&
          std::abs(executed(0))<.01 && std::abs(out.opt_u(0,0))<.01;
      solved_zero_seconds_=stuck ? solved_zero_seconds_+(command_dt_>0.?command_dt_:cfg_.step_time) : 0.;
      info.solved_zero_seconds=solved_zero_seconds_;
    }
  }

  if (out.min_distance < cfg_.collision_threshold) {
    info.raw_action = robot_.controlToAction(out.opt_u.col(0));
    info.stop = true;
    // Collision stop is an explicitly reported emergency, not a normal ramp.
    if (isDualAckermann() && measured_motion_mode_) resetCommandHistory();
    else last_command_=robot_.stoppingControl(last_command_);
    return Vec2::Zero();
  }

  if (!out.solved && cfg_.enforce_command_acceleration) {
    info.braking = true;
    return emitCommand(robot_.stoppingControl(last_command_), info);
  }

  // it only bounds a command that a degraded solve might otherwise let slip through to the robot.
  if (isDualAckermann() && dual_phase_==DualPhase::AwaitCoverage) {
    info.braking=true;
    return emitCommand(Vec2::Zero(),info);
  }
  if (isDualAckermann() && (dual_phase_==DualPhase::BrakeToTurn || dual_phase_==DualPhase::BrakeToDrive))
    info.braking=true; // keep the feasible jerk/steering-aware QP brake, not a separate component-wise ramp
  Vec2 requested=out.opt_u.col(0);
  if (isDualAckermann() && dual_phase_==DualPhase::Spin) {
    // Anticipate finite steering/acceleration settling instead of rotating at
    // maximum rate until crossing the heading handover threshold.
    const double cap=std::min(robot_.max_speed(1),1.2*std::abs(dual_heading_error_));
    requested(1)=std::clamp(requested(1),-cap,cap);
  }
  return emitCommand(requested, info);
}

Vec2 NeuPANPlanner::emitCommand(const Vec2& requested, Info& info) {
  info.raw_action = robot_.controlToAction(requested);
  const Vec2 previous=last_command_;
  last_command_ = cfg_.enforce_command_acceleration
      ? limitCommand(requested, last_command_, robot_.max_speed,
                     (robot_.acce_bound / robot_.dt).eval(), command_dt_ > 0 ? command_dt_ : cfg_.step_time)
      : requested.cwiseMax(-robot_.max_speed).cwiseMin(robot_.max_speed);
  if (isDualAckermann()) {
    if (dual_phase_==DualPhase::BrakeToTurn && requested.norm()<1e-10 && previous(0)>1e-6) {
      // Solver fallback: keep the rolling ICR while braking. Independently
      // reducing v and w can demand an unreachable intermediate wheel angle.
      double fraction=1.;const double dt=command_dt_>0 ? command_dt_ : cfg_.step_time;
      for (int i=0;i<2;++i) if (std::abs(previous(i))>1e-10)
        fraction=std::min(fraction,cfg_.max_acce(i)*dt/std::abs(previous(i)));
      last_command_=previous*std::max(0.,1.-fraction);
    }
    last_command_(0)=std::max(0.,last_command_(0));
    if (dual_phase_==DualPhase::Drive) {
      const double w=robot_.dual.rollingCurvature()*last_command_(0);
      last_command_(1)=std::clamp(last_command_(1),-w,w);
    }
    const double wheel_bound=last_command_(0)+robot_.dual.wheelOrbitRadius()*std::abs(last_command_(1));
    if (wheel_bound>robot_.dual.wheel_speed_limit) last_command_*=robot_.dual.wheel_speed_limit/wheel_bound;
  }
  normalizeDirection();
  if (isDualAckermann() && measured_motion_mode_) {
    const double dt=command_dt_>0. ? command_dt_ : cfg_.step_time;
    issued_acceleration_=((last_command_-previous)/dt)
        .cwiseMax(-cfg_.max_acce).cwiseMin(cfg_.max_acce);
  }
  return robot_.controlToAction(last_command_);
}

void NeuPANPlanner::setMeasuredMotion(const Vec2& motion) {
  if (!isDualAckermann() || !motion.allFinite())
    throw std::invalid_argument("invalid measured dual Ackermann motion");
  measured_motion_mode_=true;
  measured_motion_=motion;
}

void NeuPANPlanner::resetCommandHistory() {
  last_command_.setZero();
  issued_acceleration_.setZero();
  applied_acceleration_.setZero();
  previous_applied_.setZero();
  cur_vel_array_.setZero();
  pan_.reset();
}

void NeuPANPlanner::normalizeDirection() {
  if (!cfg_.periodic_direction || std::abs(last_command_(1)) <= std::acos(-1.)) return;
  const double period = 2.*std::acos(-1.);
  last_command_(1) = std::remainder(last_command_(1),period);
  double previous = last_command_(1);
  for (int t = 0; t < cur_vel_array_.cols(); ++t) {
    cur_vel_array_(1,t) = previous + std::remainder(cur_vel_array_(1,t)-previous,period);
    previous = cur_vel_array_(1,t);
  }
  pan_.reset();
}

void NeuPANPlanner::setAppliedCommand(const Vec2& command, double feedback_interval) {
  if (isDualAckermann() && measured_motion_mode_) {
    setMeasuredMotion(command);
    return;
  }
  if (!command.allFinite() ||
      (isOmni() ? command.norm() > robot_.max_speed(0) + 1e-6 :
       (command.cwiseAbs().array() > robot_.max_speed.array() + 1e-6).any()))
    throw std::invalid_argument("invalid applied command feedback");
  if (isDualAckermann() && cfg_.dynamic_avoidance.useMotionHistory()) {
    // A finite-slew plant can lag an issued command. Feeding that lag back
    // as the previous *issued* velocity applies the jerk ramp twice and
    // underestimates the distance required to stop. Match the ROS bridge:
    // keep issued history in the solver and measure actual motion separately.
    setMeasuredMotion(command);
    return;
  }
  if (isDualAckermann()) {
    const double dt=feedback_interval>0. ? feedback_interval : (command_dt_>0. ? command_dt_ : cfg_.step_time);
    applied_acceleration_=(command-previous_applied_)/dt;
    // A stopped actuator cannot accelerate through the forbidden reverse side.
    if (std::abs(command(0))<1e-6) applied_acceleration_(0)=0.;
    if (std::abs(command(1))<1e-6) applied_acceleration_(1)=0.;
    applied_acceleration_=applied_acceleration_.cwiseMax(-cfg_.max_acce).cwiseMin(cfg_.max_acce);
    previous_applied_=command;
  }
  last_command_ = robot_.actionToControl(command, last_command_);
  normalizeDirection();
}

void NeuPANPlanner::setCommandInterval(double seconds) {
  if (!std::isfinite(seconds) || seconds <= 0)
    throw std::invalid_argument("command interval must be positive");
  command_dt_ = std::min(seconds, cfg_.step_time);
}

void NeuPANPlanner::reset(bool reset_command) {
  ipath_.reset();
  pan_.reset();
  cur_vel_array_.setZero();
  if (reset_command) resetCommandHistory();
  clearDualPath();
  dynamic_prediction_.reset();dynamic_clock_=0.;scan_age_=0.;
  obstacle_stamp_=std::numeric_limits<double>::quiet_NaN();
}

const char* NeuPANPlanner::dualPhaseName() const {
  switch(dual_phase_) {
    case DualPhase::Drive:return "forward_tracking";
    case DualPhase::BrakeToTurn:return "brake_before_turn";
    case DualPhase::Spin:return "center_spin";
    case DualPhase::BrakeToDrive:return "brake_after_turn";
    case DualPhase::AwaitCoverage:return "await_rotation_clearance";
  }
  return "unknown";
}

InitialPath::NomRef NeuPANPlanner::dualReference(const Vec3& state) {
  const auto& d=robot_.dual;
  const bool smooth_reference=cfg_.dynamic_avoidance.adaptive_yield || cfg_.dynamic_avoidance.nrmp_primary;
  if (dual_route_.empty()) {
    for (const auto& p:ipath_.initialPath()) {
      const Vec2 q=p.head<2>();
      if (!dual_route_.empty() && (q-dual_route_.back()).norm()<1e-8) continue;
      while (dual_route_.size()>=2) {
        const Vec2 a=dual_route_.back()-dual_route_[dual_route_.size()-2],b=q-dual_route_.back();
        if (std::abs(a.x()*b.y()-a.y()*b.x())>1e-7*a.norm()*b.norm() || a.dot(b)<=0.) break;
        dual_route_.pop_back();
      }
      dual_route_.push_back(q);
    }
    if (dual_route_.size()<2) throw std::runtime_error("dual_ackermann path needs distinct points");
    original_dual_route_=dual_route_;
  }
  const size_t last=dual_route_.size()-2;
  const Vec2 xy=state.head<2>();
  const auto angle=[&](size_t i) {const Vec2 v=dual_route_[i+1]-dual_route_[i];return std::atan2(v.y(),v.x());};
  const auto sharp=[&](size_t i) {
    if (i>=last) return false;
    const double turn=std::abs(wrapToPi(angle(i+1)-angle(i)));
    return d.continuous_turns ? turn>d.corner_angle+1e-9 : turn>=d.corner_angle;
  };
  // Do not silently skip an unsmoothed corner by jumping the nearest-point index.
  while (dual_phase_==DualPhase::Drive && dual_segment_<last && !sharp(dual_segment_)) {
    const Vec2 a=dual_route_[dual_segment_],b=dual_route_[dual_segment_+1],v=b-a;
    const double fraction=(xy-a).dot(v)/v.squaredNorm();
    if (fraction<.999 && (xy-b).norm()>d.corner_stop_distance) break;
    ++dual_segment_;
  }
  if (d.continuous_turns && dual_phase_==DualPhase::Drive) {
    // A finite-radius vehicle cuts a polyline corner. Requiring it to touch
    // the old vertex (or cross that segment's end plane) can pin the MPC's
    // reference behind the vehicle forever. Project onto the next nearby
    // segments, while preserving progress and never skipping a U-turn vertex.
    double best=std::numeric_limits<double>::infinity(),ahead=0.;
    size_t chosen=dual_segment_;
    for (size_t i=dual_segment_;i<=last;++i) {
      const Vec2 a=dual_route_[i],v=dual_route_[i+1]-a;
      const double f=std::clamp((xy-a).dot(v)/v.squaredNorm(),0.,1.);
      const double gap=(xy-a-f*v).squaredNorm();
      if (gap<best-1e-10) {best=gap;chosen=i;}
      ahead+=(i==dual_segment_ ? (1.-f) : 1.)*v.norm();
      if (sharp(i) || ahead>2.*d.lookahead) break;
    }
    dual_segment_=chosen;
    if (dual_segment_<last && !sharp(dual_segment_)) {
      const Vec2 a=dual_route_[dual_segment_],b=dual_route_[dual_segment_+1];
      const Vec2 incoming=b-a,outgoing=dual_route_[dual_segment_+2]-b;
      const double turn=wrapToPi(angle(dual_segment_+1)-angle(dual_segment_));
      const double remaining=(b-xy).dot(incoming.normalized());
      const double next_progress=(xy-b).dot(outgoing.normalized());
      const double turned=wrapToPi(state(2)-angle(dual_segment_));
      // During a rolling right angle the rear axle need not visit the
      // mathematical vertex. Once the body has entered the outgoing half
      // plane and begun that turn, keep the position reference ahead of it.
      // Otherwise a short horizon can end behind a diagonal moving body and
      // the rolling-constrained QP's optimum is a permanent zero command.
      if (std::abs(turn)>.2617993878 && remaining<d.lookahead && remaining>0. &&
          next_progress>1e-4 && turned*turn>0. && std::abs(turned)>.15*std::abs(turn))
        ++dual_segment_;
    }
  }
  const Vec2 a=dual_route_[dual_segment_],b=dual_route_[dual_segment_+1],line=b-a;
  const double fraction=std::clamp((xy-a).dot(line)/line.squaredNorm(),0.,1.);
  const Vec2 projection=a+fraction*line;
  // Arc-length lookahead must walk ALL intermediate samples, not just the next
  // segment: dense rounded paths otherwise collapse the lookahead to millimeters
  // and turn tiny lateral error into repeated spurious 180-degree targets.
  Vec2 target=projection;size_t look_segment=dual_segment_;double look=d.lookahead;
  if (cfg_.dynamic_avoidance.encounter_prediction && line.dot(Vec2(std::cos(state.z()),std::sin(state.z())))>0.) {
    // A forward pass can put the orthogonal projection far beside the
    // vehicle. Allow two metres of forward travel per metre of offset
    // on this straight section to make room for the steering reversal.
    // A real U-turn or sharp corner still needs normal clearance checks.
    const double rejoin=2.*(projection-xy).norm();
    look=std::max(look,std::min(rejoin,(b-projection).norm()));
  }
  while (look>0.) {
    const Vec2 delta=dual_route_[look_segment+1]-target;
    if (delta.norm()>look) {target+=look*delta.normalized();break;}
    look-=delta.norm();target=dual_route_[look_segment+1];
    if (look_segment==last || sharp(look_segment)) break;
    ++look_segment;
  }
  const Vec2 lane_shift=cfg_.dynamic_avoidance.adaptive_yield && !local_avoidance_active_ &&
      !passage_.active() ? crossing_guard_.sideShift() : Vec2::Zero();
  target+=lane_shift;
  double desired=(target-xy).norm()>1e-7 ? std::atan2(target.y()-xy.y(),target.x()-xy.x()) : angle(dual_segment_);
  const double corner_distance=(xy-b).norm();
  // In a narrow approach the avoidance cost can stop progress a few cm before
  // the exact vertex. Permit a low-speed handover only when the WHOLE rotation
  // sweep is already certified clear; never skip into an unseen rear region.
  const Vec2& executed=measured_motion_mode_ ? measured_motion_ : last_command_;
  const bool early_handover=rotation_clearance_known_ && std::abs(executed(0))<.02 &&
      corner_distance<d.corner_handover_distance;
  const bool at_corner=sharp(dual_segment_) && (corner_distance<d.corner_stop_distance+.01 || early_handover);
  if (dual_phase_==DualPhase::Drive && (at_corner ||
      std::abs(wrapToPi(desired-state(2)))>d.heading_enter+(d.continuous_turns ? 1e-9 : 0.))) {
    dual_corner_pending_=at_corner;
    double facing=desired;
    if (smooth_reference && !at_corner &&
        look_segment>dual_segment_ && corner_distance<d.lookahead) {
      // The carrot can be beyond the first short leg on a rear retarget.
      // Split the steering change between spin and roll rather than aiming
      // straight through the first vertex from a dead stop.
      const double tangent=angle(dual_segment_);
      facing=tangent+.5*wrapToPi(desired-tangent);
    }
    if (at_corner) {
      const Vec2 next=dual_route_[dual_segment_+2]-b;
      const Vec2 aim=b+std::min(d.lookahead,next.norm())*next.normalized();
      facing=std::atan2(aim.y()-xy.y(),aim.x()-xy.x());
    }
    dual_target_yaw_=state(2)+wrapToPi(facing-state(2));
    dual_phase_=DualPhase::BrakeToTurn;
  }
  const bool stopped=std::abs(last_command_(0))<.003 && std::abs(last_command_(1))<.008 &&
      std::abs(executed(0))<.003 && std::abs(executed(1))<.008;
  if (dual_phase_==DualPhase::BrakeToTurn && stopped && dual_corner_pending_) {
    // An executed stop can differ from the point where braking started. Face
    // the next lookahead from the ACTUAL stopped pose, not the stale entry
    // pose; otherwise a delayed chassis turns toward the wrong side of a corner.
    const Vec2 next=dual_route_[dual_segment_+2]-b;
    const Vec2 aim=b+std::min(d.lookahead,next.norm())*next.normalized();
    dual_target_yaw_=state(2)+wrapToPi(std::atan2(aim.y()-xy.y(),aim.x()-xy.x())-state(2));
  }
  const double error=wrapToPi(dual_target_yaw_-state(2));
  if (dual_phase_==DualPhase::BrakeToTurn && stopped)
    dual_phase_=rotation_clearance_known_ ? DualPhase::Spin : DualPhase::AwaitCoverage;
  if (dual_phase_==DualPhase::AwaitCoverage && rotation_clearance_known_ && stopped) dual_phase_=DualPhase::Spin;
  if (dual_phase_==DualPhase::Spin && !rotation_clearance_known_) dual_phase_=DualPhase::BrakeToTurn;
  if (dual_phase_==DualPhase::Spin && std::abs(error)<d.heading_exit) dual_phase_=DualPhase::BrakeToDrive;
  if (dual_phase_==DualPhase::BrakeToDrive && stopped) {
    if (std::abs(error)>d.heading_enter) dual_phase_=DualPhase::BrakeToTurn;
    else {
      if (dual_corner_pending_) ++dual_segment_;
      dual_corner_pending_=false;dual_phase_=DualPhase::Drive;cur_vel_array_.setZero();pan_.reset();
      desired=dual_target_yaw_;
    }
  }
  dual_heading_error_=dual_phase_==DualPhase::Drive ? wrapToPi(desired-state(2)) : error;
  pan_.nrmp().setDualSpin(dual_phase_==DualPhase::Spin || dual_phase_==DualPhase::BrakeToDrive ||
      (dual_phase_==DualPhase::BrakeToTurn && std::abs(last_command_(0))<1e-6));
  InitialPath::NomRef out;
  out.nom_s.resize(3,robot_.T+1);out.ref_s.resize(3,robot_.T+1);
  out.nom_u=cur_vel_array_;out.ref_us=Vec::Zero(robot_.T);out.nom_s.col(0)=state;
  Vec3 predicted=state;
  for (int t=0;t<robot_.T;++t) {
    if (dual_phase_==DualPhase::Spin) out.nom_u(0,t)=0.;
    predicted=robot_.predict(predicted,out.nom_u.col(t));out.nom_s.col(t+1)=predicted;
  }
  if (dual_phase_!=DualPhase::Drive) {
    for (int t=0;t<=robot_.T;++t) {
      out.ref_s.col(t)=state;
      if (dual_phase_==DualPhase::Spin) out.ref_s(2,t)=state(2)+error;
    }
    return out;
  }
  driveReference(state,out,target,desired,lane_shift);
  return out;
}

// Pure rollout of a rolling reference. A scan-derived lateral reference, when
// present, must affect both the heading and the speed along the same curve.
// This function never advances a segment, changes a phase or issues a command.
void NeuPANPlanner::driveReference(const Vec3& state, InitialPath::NomRef& out, const Vec2& target,
    double desired, const Vec2& lane_shift, const LaneCurve* curve) const {
  const auto& d=robot_.dual;
  const bool smooth_reference=cfg_.dynamic_avoidance.adaptive_yield || cfg_.dynamic_avoidance.nrmp_primary;
  const Vec2 xy=state.head<2>();
  const Vec2& executed=measured_motion_mode_ ? measured_motion_ : last_command_;
  const size_t last=dual_route_.size()-2;
  const auto angle=[&](size_t i) {const Vec2 v=dual_route_[i+1]-dual_route_[i];return std::atan2(v.y(),v.x());};
  const auto sharp=[&](size_t i) {
    if (i>=last) return false;
    const double turn=std::abs(wrapToPi(angle(i+1)-angle(i)));
    return d.continuous_turns ? turn>d.corner_angle+1e-9 : turn>=d.corner_angle;
  };
  // Recompute after a corner handover, then follow arc distance without crossing
  // a sharp vertex until the explicit brake/spin transition has completed.
  size_t segment=dual_segment_;
  const Vec2 start=dual_route_[segment],delta=dual_route_[segment+1]-start;
  Vec2 reference=start+std::clamp((xy-start).dot(delta)/delta.squaredNorm(),0.,1.)*delta;
  double speed=ref_speed_;
  if (d.preview_speed) {
    speed=std::min(speed,approach_cap_);
    // Distance along the route, including dense fillets. Use the turning
    // angle per unit length, not a fixed angle per waypoint.
    const double delay=d.reaction_time+robot_.dt+d.braking_acceleration/d.command_linear_jerk;
    const bool adaptive=smooth_reference;
    // Begin braking before the steering lookahead encounters the corner.
    // Include the slew of angular acceleration and the finite wheel angles.
    const double settle=adaptive ? robot_.max_speed(1)/cfg_.max_acce(1)+
        cfg_.max_acce(1)/d.command_angular_jerk : 0.;
    const double upstream=adaptive ? d.lookahead+cfg_.ref_speed*settle : 0.;
    const double reach=speed*delay+speed*speed/(2.*d.braking_acceleration)+d.lookahead+upstream;
    double arc=(dual_route_[segment+1]-reference).norm();
    for (size_t i=segment;i<=last && arc<=reach;++i) {
      if (i==last || sharp(i)) {
        const double end=i==last ? .5*cfg_.ipath.arrive_threshold : d.corner_stop_distance;
        speed=std::min(speed,std::max(.015,approachSpeed(arc-end,0.,d,robot_.dt)));
        break;
      }
      const double next=(dual_route_[i+2]-dual_route_[i+1]).norm();
      const double span=std::min(d.lookahead,.5*(next+(dual_route_[i+1]-dual_route_[i]).norm()));
      const double k=std::min(d.rollingCurvature(),std::abs(wrapToPi(angle(i+1)-angle(i)))/
                              std::max(1e-6,span));
      if (k>1e-6) {
        const double turn=std::min(robot_.max_speed(1)/k,d.wheel_speed_limit/(1.+k*d.wheelOrbitRadius()));
        speed=std::min(speed,approachSpeed(arc-upstream,turn,d,robot_.dt));
      }
      arc+=next;
    }
  }
  if (smooth_reference) {
    // After a vertex handover the preceding turn no longer appears in the
    // forward route. Do not release to full speed until the actual vehicle
    // finishes steering back towards the tangent.
    const double rate=std::max(std::abs(executed(1)),std::abs(last_command_(1)));
    const double error=curve ? wrapToPi(desired-state.z()) : dual_heading_error_;
    const double turn=std::max(std::abs(error),rate*robot_.dt);
    const double curvature=std::min(d.rollingCurvature(),
        2.*std::abs(std::sin(turn))/std::max(d.corner_stop_distance,(target-xy).norm()));
    if (curvature>1.e-6) speed=std::min(speed,robot_.max_speed(1)/curvature);
    const double angular_fraction=std::clamp(rate/robot_.max_speed(1),0.,1.);
    const double min_turn=robot_.max_speed(1)/d.rollingCurvature();
    // This steering comfort cap alone must not cause creeping through a
    // gentle bend. Retain every tighter geometry, stop and collision bound.
    const double comfort=min_turn+(ref_speed_-min_turn)*std::pow(1.-angular_fraction,2);
    speed=std::min(speed,std::max(cfg_.local_avoidance.min_cruise_speed,comfort));
  }
  if (crossing_guard_.observing() || crossing_guard_.bypassing())
    speed=std::min(speed,cfg_.dynamic_avoidance.observation_speed);
  if (passage_.active() && passage_.ahead(state)<=passage_.span)
    speed=std::min(speed,cfg_.local_avoidance.passage_speed);
  if (cfg_.dynamic_avoidance.adaptive_yield) {
    // Track a small velocity reserve to absorb the finite response of the
    // plant. Never floor the QP output or override braking for a hazard.
    const double reserve=.5*d.command_linear_jerk*robot_.dt*robot_.dt+d.braking_acceleration*robot_.dt;
    const double minimum=cfg_.local_avoidance.min_cruise_speed+reserve;
    if (speed>=cfg_.local_avoidance.min_cruise_speed && speed<minimum)
      speed=std::min(minimum,ref_speed_);
  }
  const double stop_distance=(xy-dual_route_[segment+1]).norm();
  if (sharp(segment)) {
    // Include acceleration slew and one control period in the braking envelope;
    // an acceleration-only sqrt(2*a*distance) reacts too late with jerk limits.
    const double accel=std::min(robot_.acce_bound(0)/robot_.dt,d.braking_acceleration);
    const double delay=accel/d.command_linear_jerk+robot_.dt+d.reaction_time;
    const double available=std::max(0.,stop_distance-d.corner_stop_distance-.01);
    const double feasible=accel*(std::sqrt(delay*delay+2.*available/accel)-delay);
    speed=std::min(speed,std::max(.015,feasible));
  }
  if (segment==last) speed=std::min(speed,std::max(.015,.9*stop_distance));
  if (!smooth_reference)
    speed*=std::max(.25,std::cos(dual_heading_error_));
  if (d.continuous_turns && d.curvature_reference) {
    // Construct a *forward-feasible* horizon instead of repeatedly aiming the
    // optimizer at the orthogonal projection behind a turning chassis. The
    // geometric guidance uses a rolling curvature, with wheel-angle slew and
    // a conservative goal braking envelope. DUNE/NRMP still optimize and emit
    // the final command, including collision, acceleration and jerk limits.
    Vec3 guided=state;out.ref_s.col(0)=state;
    const double half_axle=d.axle_distance/2.,half_track=d.track_width/2.;
    double curvature=last_command_(0)>.003 ? last_command_(1)/last_command_(0) : 0.;
    curvature=std::clamp(curvature,-d.rollingCurvature(),d.rollingCurvature());
    double steer=std::copysign(std::atan2(std::abs(curvature)*half_axle,
                                        1.-std::abs(curvature)*half_track),curvature);
    const double reference_jerk=d.reference_linear_jerk>0. ?
        d.reference_linear_jerk : d.command_linear_jerk;
    const bool stop_at_corner=d.reference_linear_jerk>0. && sharp(segment);
    // For a jerk-limited ramp down from speed v to zero, the trapezoidal
    // acceleration profile needs v/2 * (v/a + a/j) metres. This is also
    // an upper bound on the distance for a triangular ramp. Reserve one
    // prediction interval, but keep the current approach limits intact.
    const double delay=robot_.dt+.5*d.braking_acceleration/reference_jerk;
    const double reserve=d.braking_acceleration*delay;
    double guided_v=last_command_(0),guided_accel=
        measured_motion_mode_ ? issued_acceleration_(0) : applied_acceleration_(0);
    // An outstanding forward command while physically stationary often
    // indicates wheel alignment. Do not integrate a full acceleration ramp
    // from unexecuted controls. All hard QP constraints remain unchanged.
    const bool not_rolling=d.reference_linear_jerk>0. && measured_motion_mode_ &&
        std::abs(measured_motion_.x())<.003 && guided_v>.003;
    if (not_rolling) guided_accel=0.;
    for (int t=0;t<robot_.T;++t) {
      size_t index=dual_segment_;double best=std::numeric_limits<double>::infinity();
      Vec2 on_path=reference;double walk=0.;
      for (size_t i=dual_segment_;i<=last;++i) {
        const Vec2 a=dual_route_[i],v=dual_route_[i+1]-a;
        const double f=std::clamp((guided.head<2>()-a).dot(v)/v.squaredNorm(),0.,1.);
        const Vec2 q=a+f*v;const double gap=(guided.head<2>()-q).squaredNorm();
        if (gap<best) {best=gap;on_path=q;index=i;}
        walk+=(i==dual_segment_ ? (1.-f) : 1.)*v.norm();
        if (sharp(i) || walk>2.*d.lookahead) break;
      }
      Vec2 carrot=on_path;double left=d.lookahead;
      while (left>0.) {
        const Vec2 delta=dual_route_[index+1]-carrot;
        if (delta.norm()>left) {carrot+=left*delta.normalized();break;}
        left-=delta.norm();carrot=dual_route_[index+1];
        if (index==last || sharp(index)) break;
        ++index;
      }
      carrot+=lane_shift;
      if (curve && index==dual_segment_) carrot+=curve->shift(carrot);
      const Vec2 relative=worldToBody(carrot-guided.head<2>(),guided(2));
      double wanted=2.*relative.y()/std::max(1e-6,relative.squaredNorm());
      wanted=std::clamp(wanted,-d.rollingCurvature(),d.rollingCurvature());
      const double desired_steer=std::copysign(std::atan2(std::abs(wanted)*half_axle,
                                      1.-std::abs(wanted)*half_track),wanted);
      steer+=std::clamp(desired_steer-steer,-d.steering_rate*robot_.dt,d.steering_rate*robot_.dt);
      const double tangent=std::tan(std::abs(steer));
      curvature=std::copysign(tangent/(half_axle+half_track*tangent),steer);
      const double goal_distance=(guided.head<2>()-dual_route_.back()).norm();
      double forward=std::min(speed,.8*goal_distance);
      if (stop_at_corner) {
        const double remaining=(dual_route_[dual_segment_+1]-guided.head<2>()).norm();
        const double cap=std::sqrt(reserve*reserve+2.*d.braking_acceleration*
                                   std::max(0.,remaining-.5*d.corner_stop_distance))-reserve;
        forward=std::min(forward,std::max(.015,cap));
      }
      forward=std::min(forward,std::sqrt(2.*d.braking_acceleration*
                                std::max(0.,goal_distance-cfg_.ipath.arrive_threshold*.5)));
      if (std::abs(curvature)>1e-9) forward=std::min(forward,robot_.max_speed(1)/std::abs(curvature));
      forward=std::min(forward,d.wheel_speed_limit/(1.+d.wheelOrbitRadius()*std::abs(curvature)));
      const double amax=robot_.acce_bound(0)/robot_.dt;
      double target_accel=std::clamp((forward-guided_v)/robot_.dt,-amax,amax);
      if (smooth_reference) {
        // Begin unwinding acceleration before reaching the velocity cap.
        // A step clamp alone overshoots and alternately brakes/accelerates.
        const double dv=forward-guided_v;
        const double j=reference_jerk, half=.5*j*robot_.dt;
        const double ramp=std::sqrt(half*half+2.*j*std::abs(dv))-half;
        target_accel=std::clamp(std::copysign(std::min(ramp,std::abs(dv)/robot_.dt),dv),
                                -d.braking_acceleration,
                                d.reference_forward_acceleration>0. ? d.reference_forward_acceleration : amax);
      }
      if (not_rolling) target_accel=std::min(0.,target_accel);
      guided_accel+=std::clamp(target_accel-guided_accel,
          -reference_jerk*robot_.dt,reference_jerk*robot_.dt);
      guided_v=std::clamp(guided_v+guided_accel*robot_.dt,0.,robot_.max_speed(0));
      forward=std::min(guided_v,d.wheel_speed_limit/(1.+d.wheelOrbitRadius()*std::abs(curvature)));
      out.ref_us(t)=forward;
      guided=robot_.predict(guided,Vec2(forward,forward*curvature));
      out.ref_s.col(t+1)=guided;
    }
    return;
  }
  for (int t=0;t<=robot_.T;++t) {
    if (t>0) {
      double distance=speed*robot_.dt;
      while (distance>0.) {
        const Vec2 end=dual_route_[segment+1],v=end-reference;
        if (v.norm()>distance) {reference+=distance*v.normalized();break;}
        distance-=v.norm();reference=end;
        if (segment==last || sharp(segment)) break;
        ++segment;
      }
    }
    out.ref_s.col(t).head<2>()=reference;
    out.ref_s(2,t)=state(2)+wrapToPi(desired-state(2));
    if (t<robot_.T) out.ref_us(t)=speed;
  }
}

}  // namespace neupan
