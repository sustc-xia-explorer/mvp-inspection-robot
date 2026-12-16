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
        (d.stationary_confirm>0. && (d.crossing_horizon<=0. ||
         d.stationary_confirm<.4 || d.stationary_confirm>d.history_horizon ||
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
        d.static_match_distance>d.cluster_distance || d.confirmation_frames<2 || d.confirmation_frames>10)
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
    DYNAMIC_VALUE(history_horizon);
    DYNAMIC_VALUE(static_match_distance);
    DYNAMIC_VALUE(crossing_horizon);DYNAMIC_VALUE(oncoming_side_buffer);
    DYNAMIC_VALUE(close_yield_hold);
    DYNAMIC_VALUE(stationary_confirm);DYNAMIC_VALUE(observation_speed);
    DYNAMIC_VALUE(observation_distance);
    l.release_frames=d["release_frames"].as<int>(l.release_frames);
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
    c.adjust.eta = a["eta"].as<double>(c.adjust.eta);
    c.adjust.d_max = a["d_max"].as<double>(c.adjust.d_max);
    c.adjust.d_min = a["d_min"].as<double>(c.adjust.d_min);
    c.adjust.ro_obs = a["ro_obs"].as<double>(c.adjust.ro_obs);
    c.adjust.bk = a["bk"].as<double>(c.adjust.bk);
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
  const bool yield_enabled=dynamic.enabled && dynamic.crossing_horizon>0.;
  const Vec2& executed=measured_motion_mode_ ? measured_motion_ : last_command_;
  if (yield_enabled) {
    // Use the unthrottled approach speed throughout the stop. Shrinking the
    // lookahead as velocity tends to zero would cause stop/start chatter.
    const double v=std::max({cfg_.ref_speed,executed(0),last_command_(0)});
    const double a=cfg_.dual.braking_acceleration;
    const double delay=cfg_.dual.reaction_time+cfg_.step_time+a/cfg_.dual.command_linear_jerk;
    // A rejoin connector also has its own segment indices, even when the
    // original detour flag has cleared. Never index the original with those.
    const size_t section=dual_route_==original_dual_route_ ? dual_segment_ : original_dual_segment_;
    const Vec2* segment=dynamic.stationary_confirm>0. && section+1<original_dual_route_.size()
        ? &original_dual_route_[section] : nullptr;
    crossing_guard_.update(prediction,stamp,state,cfg_.length,cfg_.width,
        cfg_.collision_threshold+cfg_.local_avoidance.replan_margin,
        v,v*delay+v*v/(2.*a),dynamic,segment,segment ? segment+1 : nullptr);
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

  InitialPath::NomRef nom = isDualAckermann() ? dualReference(state) :
      ipath_.generateNomRefState(state, cur_vel_array_, ref_speed_);

  bool local_blocked=false;
  const bool was_waiting=local_waiting_;
  const bool retry_stalled=yield_enabled && solved_zero_seconds_>=1.0 &&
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
      const auto next=findPassage(state,original_dual_route_[i],original_dual_route_[i+1],
          points,cfg_.length,cfg_.width,cfg_.collision_threshold,
          robot_.dual.rollingCurvature(),local_options);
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
    double occupied=0.;
    for (int i=0;i<points.cols();++i) {
      const Vec2 rel=points.col(i)-state.head<2>();
      const double x=rel.dot(forward);
      if (x<0. || std::abs(rel.dot(left))>.5*cfg_.width+margin) continue;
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
  } else if (passage_.active() && !retry_stalled) {
    local_waiting_=false;
    local_retry_elapsed_+=dt;
    repair.strategy="passage_lane";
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
    repair=proposeLocalDetour(state,dual_route_,dual_segment_,route_points,
        cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
        local_options,local_avoidance_side_,false);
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
            local_options,local_avoidance_side_,true);
      if (!repair.changed)
        repair=proposeLocalDetour(state,dual_route_,dual_segment_,route_points,
            cfg_.length,cfg_.width,cfg_.collision_threshold,robot_.dual.rollingCurvature(),
            local_options,local_avoidance_side_,true);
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
  } else if (yield_enabled && was_waiting && dual_phase_==DualPhase::Drive) {
    // Drop the stopped nominal once. Preserve issued commands, acceleration,
    // measured motion and all independent proximity protections.
    recovering_=true;pan_.reset();cur_vel_array_.setZero();nom=dualReference(state);
  } else if (recovering_ && executed(0)>=.05 && std::abs(dual_heading_error_)<=std::acos(-1.)/18.) {
    recovering_=false;
  }

  const PAN::Output out =
      pan_.forward(nom.nom_s, nom.nom_u, nom.ref_s, nom.ref_us, points,
          cfg_.enforce_command_acceleration ? &last_command_ : nullptr,
          command_dt_ > 0 ? command_dt_ : cfg_.step_time,
          isDualAckermann() ? (measured_motion_mode_ ? &issued_acceleration_ : &applied_acceleration_) : nullptr,
          cfg_.dynamic_avoidance.enabled ? &prediction.velocities : nullptr);

  cur_vel_array_ = out.opt_u;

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
    info.local_avoidance_reason=repair.reason;info.local_avoidance_strategy=repair.strategy;
    info.local_search_attempts=repair.search_attempts;info.local_search_expanded=repair.expanded;
    info.local_search_bounds_rejected=repair.bounds_rejected;
    info.local_route_heading_error=repair.heading_error;
    if (local_blocked) info.motion_phase="local_avoidance_waiting";
    if (local_blocked) info.braking=true;
    if (recovering_ && dual_phase_==DualPhase::Drive)
      info.motion_phase="local_avoidance_recovering";
    if (yield_enabled) {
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
  dynamic_prediction_.reset();dynamic_clock_=0.;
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
  while (look>0.) {
    const Vec2 delta=dual_route_[look_segment+1]-target;
    if (delta.norm()>look) {target+=look*delta.normalized();break;}
    look-=delta.norm();target=dual_route_[look_segment+1];
    if (look_segment==last || sharp(look_segment)) break;
    ++look_segment;
  }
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
  // Recompute after a corner handover, then follow arc distance without crossing
  // a sharp vertex until the explicit brake/spin transition has completed.
  size_t segment=dual_segment_;
  const Vec2 start=dual_route_[segment],delta=dual_route_[segment+1]-start;
  Vec2 reference=start+std::clamp((xy-start).dot(delta)/delta.squaredNorm(),0.,1.)*delta;
  double speed=ref_speed_;
  if (crossing_guard_.observing() || crossing_guard_.bypassing())
    speed=std::min(speed,cfg_.dynamic_avoidance.observation_speed);
  if (passage_.active() && passage_.ahead(state)<=passage_.span)
    speed=std::min(speed,cfg_.local_avoidance.passage_speed);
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
    double guided_v=last_command_(0),guided_accel=
        measured_motion_mode_ ? issued_acceleration_(0) : applied_acceleration_(0);
    for (int t=0;t<robot_.T;++t) {
      size_t index=dual_segment_;double best=std::numeric_limits<double>::infinity();
      Vec2 on_path=projection;double walk=0.;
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
      forward=std::min(forward,std::sqrt(2.*d.braking_acceleration*
                                std::max(0.,goal_distance-cfg_.ipath.arrive_threshold*.5)));
      if (std::abs(curvature)>1e-9) forward=std::min(forward,robot_.max_speed(1)/std::abs(curvature));
      forward=std::min(forward,d.wheel_speed_limit/(1.+d.wheelOrbitRadius()*std::abs(curvature)));
      const double amax=robot_.acce_bound(0)/robot_.dt;
      const double target_accel=std::clamp((forward-guided_v)/robot_.dt,-amax,amax);
      guided_accel+=std::clamp(target_accel-guided_accel,
          -d.command_linear_jerk*robot_.dt,d.command_linear_jerk*robot_.dt);
      guided_v=std::clamp(guided_v+guided_accel*robot_.dt,0.,robot_.max_speed(0));
      forward=std::min(guided_v,d.wheel_speed_limit/(1.+d.wheelOrbitRadius()*std::abs(curvature)));
      out.ref_us(t)=forward;
      guided=robot_.predict(guided,Vec2(forward,forward*curvature));
      out.ref_s.col(t+1)=guided;
    }
    return out;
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
  return out;
}

}  // namespace neupan
