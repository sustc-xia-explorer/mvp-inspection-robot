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
#include "neupan/turn_integral.hpp"
#include "neupan/feedback_fit.hpp"
#include "neupan/command_limiter.hpp"
#include "neupan/rear_motion.hpp"
#include "neupan/held_departure.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <cmath>
#include <limits>

namespace neupan {

namespace {

Robot makeRobot(const NeuPANPlanner::Config& c) {
  Robot r=Robot::rectangle(c.kinematics, c.receding, c.step_time, c.max_speed,
                              c.max_acce, c.length, c.width, c.wheelbase);
  r.dual=c.dual;
  if (c.adjust.planning_steer>0.) r.dual.rolling_steering_limit=c.adjust.planning_steer;
  return r;
}

// cfg_ is the first member, so this runs before the robot and the blocks.
const NeuPANPlanner::Config& validated(const NeuPANPlanner::Config& c) {
  NeuPANPlanner::validate(c);
  return c;
}

} // namespace
void NeuPANPlanner::validate(const Config& c) {
  const auto fail = [](const std::string& what) {
    throw std::runtime_error("neupan config: " + what);
  };
  const NRMPParams& a = c.adjust;

  if (c.receding < 1 || !std::isfinite(c.step_time) || c.step_time <= 0.0)
    fail("receding must be >= 1 and step_time > 0");
  if (!std::isfinite(c.control_period) || c.control_period<0.)
    fail("invalid feedback control period");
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

  if (!(a.planning_steer>=0. && a.planning_steer<c.dual.steering_limit))
    fail("planning_steer exceeds mechanical limit");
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
  if (!std::isfinite(c.goal_deceleration) || c.goal_deceleration<0. ||
      c.goal_deceleration>c.max_acce.x() || !std::isfinite(c.goal_response_s) ||
      c.goal_response_s<0. || c.goal_response_s>1.)
    fail("invalid terminal speed envelope");
  if (!std::isfinite(c.odometry_gate) || c.odometry_gate<0. ||
      !std::isfinite(c.odometry_age_s) || c.odometry_age_s<0. || c.odometry_age_s>c.step_time ||
      !std::isfinite(c.feedback_sample_s) || c.feedback_sample_s<0. || c.feedback_sample_s>c.step_time ||
      (c.odometry_gate>0. && c.kinematics!=Kinematics::DualAckermann))
    fail("invalid rolling odometry consistency settings");
  if (!c.feedback_response_s.allFinite() || c.feedback_response_s.minCoeff()<0. ||
      (c.feedback_response_s.maxCoeff()>0. &&
       (c.feedback_sample_s<.001 || c.odometry_gate<=0. ||
        c.feedback_response_s.maxCoeff()>2.*c.step_time)))
    fail("invalid feedback response intervals");
  if (c.feedback_stop_interpolation && (c.odometry_gate<=0. || c.feedback_sample_s<.001))
    fail("feedback_stop_interpolation needs sampled velocity feedback");
  if (!(c.feedback_turn_blend>=0. && c.feedback_turn_blend<=1.) ||
      (c.feedback_turn_blend>0. && !c.feedback_stop_interpolation))
    fail("feedback_turn_blend requires sampled stop interpolation");
  if (c.feedback_cut_fit && (!c.feedback_stop_interpolation ||
      c.feedback_response_s.maxCoeff()<=0. || !(c.dual.linear_jerk>0. && c.dual.angular_jerk>0.)))
    fail("feedback_cut_fit requires sampled feedback, response times and positive jerk limits");
  if (!(c.feedback_fit_weight>=0. && c.feedback_fit_weight<=1.) ||
      (c.feedback_fit_weight>0. && !c.feedback_cut_fit))
    fail("feedback_fit_weight requires feedback_cut_fit and a weight in [0,1]");

  const auto& d=c.dynamic_avoidance;
  if (c.kinematics==Kinematics::DualAckermann &&
      (!c.ipath.arc_length_sampling || c.ipath.turn_rate!=0. || !d.nrmp_primary))
    fail("dual_ackermann requires unmodified arc-length sampling");
  if (d.enabled && (!(d.cluster_distance>0. && d.max_cluster_radius>0. &&
      d.moving_speed>0. && d.max_speed>0. && d.velocity_alpha>0. && d.velocity_alpha<=1. &&
      d.confirmation_frames>=2 && d.min_motion_points>=4 && d.static_match_distance>0. &&
      d.static_match_distance<=d.cluster_distance && d.history_horizon>0. &&
      d.stationary_confirm>0. && d.coast_duration>=0. && d.acceleration_preview>=0.)))
    fail("invalid motion model");
  if (!(c.pan.iter_num>0 && c.pan.dune_max_num>0 && c.adjust.max_num>0 &&
        std::isfinite(c.pan.radius_scale) && c.pan.radius_scale>=0. &&
        c.pan.refine_rounds>=0 && c.pan.flow_time_band>=0. && c.pan.initial_sigma>=0. && c.pan.radius_sigma>=0. && c.pan.velocity_sigma>=0. && c.pan.flow_sigma>=0. && c.pan.track_sigma>=0. && c.ref_speed>=0. && a.q_s.allFinite() &&
        (a.q_s.array()>=0).all() && a.p_u>=0. && a.bk>=0. && a.ro_obs>=0.))
    fail("invalid PAN parameters");
}

NeuPANPlanner::NeuPANPlanner(const Config& config)
    : cfg_(validated(config)),
      robot_(makeRobot(config)),
      ipath_(robot_, config.ref_speed, config.ipath),
      pan_(robot_, config.dune_checkpoint, config.adjust, config.pan),
      dynamic_prediction_(config.dynamic_avoidance),
      cur_vel_array_(Mat2X::Zero(2, config.receding)) {}

NeuPANPlanner NeuPANPlanner::fromYaml(const std::string& yaml_path,
                                      const std::string& checkpoint_override,
                                      double forward_speed_limit) {
  const YAML::Node y = YAML::LoadFile(yaml_path);
  Config c;

  c.receding = y["receding"].as<int>(c.receding);
  c.step_time = y["step_time"].as<double>(c.step_time);
  c.control_period = y["control_period"].as<double>(c.control_period);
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
    c.ipath.bend_projection=ip["bend_projection"].as<double>(0.);
    if (!(c.ipath.bend_projection>=0.) || !std::isfinite(c.ipath.bend_projection))
      throw std::invalid_argument("invalid projection bend weight");
    c.ipath.tangent_length=ip["tangent_length"].as<double>(0.);
    if (!(c.ipath.tangent_length>=0.) || !std::isfinite(c.ipath.tangent_length))
      throw std::invalid_argument("invalid tangent length");
    c.ipath.projection_weight=ip["projection_weight"].as<double>(0.);
    if (!(c.ipath.projection_weight>=0.) || !std::isfinite(c.ipath.projection_weight))
      throw std::invalid_argument("invalid arc projection weight");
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
    c.odometry_gate=d["odometry_gate"].as<double>(0.);
    c.use_map_pose=d["use_map_pose"].as<bool>(false);
    c.goal_deceleration=d["goal_deceleration"].as<double>(0.);
    c.goal_response_s=d["goal_response_s"].as<double>(0.);
    c.odometry_age_s=d["odometry_age_s"].as<double>(0.);
    c.feedback_sample_s=d["feedback_sample_s"].as<double>(0.);
    c.feedback_stop_interpolation=d["feedback_stop_interpolation"].as<bool>(false);
    c.feedback_turn_blend=d["feedback_turn_blend"].as<double>(0.);
    c.feedback_cut_fit=d["feedback_cut_fit"].as<bool>(false);
    c.feedback_fit_weight=d["feedback_fit_weight"].as<double>(0.);
    if (d["feedback_response_s"]) {
      const auto response=d["feedback_response_s"].as<std::vector<double>>();
      if (response.size()!=3) throw std::invalid_argument("feedback_response_s requires three values");
      c.feedback_response_s=Vec3(response[0],response[1],response[2]);
    }
    c.dual.continuous_turns=d["continuous_turns"].as<bool>(false);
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


  // Only the frozen Python global planner consumes connector_steering.
  // Reject legacy local guidance configuration instead of silently ignoring it.
  if (const auto local=y["local_avoidance"]) {
    for (auto pair:local) {
      const auto key=pair.first.as<std::string>();
      if (key!="connector_steering" && !(key=="enabled" && !pair.second.as<bool>()))
        throw std::invalid_argument("unsupported local option "+key);
    }
  }
  if (const auto p = y["pan"]) {
    c.pan.iter_num = p["iter_num"].as<int>(c.pan.iter_num);
    c.pan.compensate_scan_age=p["compensate_scan_age"].as<bool>(false);
    c.pan.flush_denormals = p["flush_denormals"].as<bool>(false);
    c.pan.flow_time_band=p["flow_time_band"].as<double>(0.);
    c.pan.extended_search=p["extended_search"].as<bool>(false);
    c.pan.nonlinear_rollout=p["nonlinear_rollout"].as<bool>(false);
    c.pan.sample_clock=p["sample_clock"].as<bool>(false);
    c.pan.sample_slew=p["sample_slew"].as<bool>(false);
    c.pan.curvature_basis=p["curvature_basis"].as<bool>(false);
    c.pan.absolute_basis=p["absolute_basis"].as<bool>(false);
    c.pan.refine_rounds=p["refine_rounds"].as<int>(0);
    c.pan.registration_floor=p["registration_floor"].as<double>(0.);
    if(!(c.pan.registration_floor>=0.) || !std::isfinite(c.pan.registration_floor))
      throw std::invalid_argument("invalid registration noise floor");
    c.pan.registration_sigma=p["registration_sigma"].as<double>(0.);
    if(!(c.pan.registration_sigma>=0.) || !std::isfinite(c.pan.registration_sigma))
      throw std::invalid_argument("invalid registration uncertainty");
    c.pan.initial_sigma=p["initial_sigma"].as<double>(0.);
    c.pan.radius_scale=p["radius_scale"].as<double>(0.);
    c.pan.radius_sigma=p["radius_sigma"].as<double>(0.);
    c.pan.velocity_sigma=p["velocity_sigma"].as<double>(0.);
    c.pan.flow_sigma=p["flow_sigma"].as<double>(0.);
    c.pan.track_sigma=p["track_sigma"].as<double>(0.);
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
    DYNAMIC_VALUE(moving_hold);DYNAMIC_VALUE(replan_interval);
    DYNAMIC_VALUE(history_horizon);DYNAMIC_VALUE(velocity_window);DYNAMIC_VALUE(acceleration_preview);DYNAMIC_VALUE(coast_duration);
    DYNAMIC_VALUE(static_match_distance);
    DYNAMIC_VALUE(clipped_face_tolerance);
    DYNAMIC_VALUE(arc_consistency);

    DYNAMIC_VALUE(stationary_confirm);
    l.nrmp_primary=d["nrmp_primary"].as<bool>(true);
    l.corner_witness=d["corner_witness"].as<bool>(false);
    l.fragment_witness=d["fragment_witness"].as<bool>(false);
    l.aperture_witness=d["aperture_witness"].as<bool>(false);
    l.surface_reacquisition=d["surface_reacquisition"].as<bool>(false);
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

    if (a["encounter_weight"] || a["route_band_weight"] || a["terminal_curvature_weight"])
      throw std::invalid_argument("unsupported external guidance parameters");
    c.adjust.eta = a["eta"].as<double>(c.adjust.eta);
    c.adjust.d_max = a["d_max"].as<double>(c.adjust.d_max);
    c.adjust.d_min = a["d_min"].as<double>(c.adjust.d_min);
    c.adjust.ro_obs = a["ro_obs"].as<double>(c.adjust.ro_obs);
    c.adjust.lag_s=Vec2(a["drive_lag_s"].as<double>(0.),a["steer_lag_s"].as<double>(0.));
    c.adjust.rate_rollout=Vec2(a["rate_drive"].as<double>(0.),a["rate_yaw"].as<double>(0.));
    c.adjust.rate_delays=c.feedback_response_s;
    c.adjust.feedback_dynamics=a["feedback_dynamics"].as<bool>(false);
    c.adjust.planning_steer=a["planning_steer"].as<double>(0.);
    c.adjust.response_weight=Vec2(a["drive_response"].as<double>(0.),a["yaw_response"].as<double>(0.));
    c.adjust.inertia_blend=Vec2(a["drive_memory"].as<double>(0.),a["yaw_memory"].as<double>(0.));
    c.adjust.extent_variance=a["extent_variance"].as<double>(0.);
    c.adjust.along_track=a["along_track"].as<double>(0.);
    c.adjust.cross_track=a["cross_track"].as<double>(0.);
    c.adjust.turn_tracking=a["turn_tracking"].as<double>(0.);
    if (!(c.adjust.along_track>=0. && c.adjust.cross_track>=0. && c.adjust.turn_tracking>=0.) ||
        !std::isfinite(c.adjust.along_track+c.adjust.cross_track+c.adjust.turn_tracking))
      throw std::invalid_argument("invalid tracking cost");
    c.adjust.tracking_scale=a["tracking_scale"].as<double>(0.);
    c.adjust.coast_cost=a["coast_cost"].as<double>(0.);
    c.adjust.coast_time=a["coast_time"].as<double>(.18);
    c.adjust.goal_cost=a["goal_cost"].as<double>(0.);
    c.adjust.goal_radius=c.ipath.arrive_threshold;
    c.adjust.goal_bearing=a["goal_bearing"].as<double>(0.);
    c.adjust.frontal_sigma=a["frontal_sigma"].as<double>(0.);
    if(!(c.adjust.frontal_sigma>=0.) || !std::isfinite(c.adjust.frontal_sigma))
      throw std::invalid_argument("invalid axial registration error");
    c.adjust.closing_sigma=a["closing_sigma"].as<double>(0.);
    if(!(c.adjust.closing_sigma>=0.) || !std::isfinite(c.adjust.closing_sigma))
      throw std::invalid_argument("invalid range uncertainty");
    c.adjust.arc_sigma=a["arc_sigma"].as<double>(0.);
    if(!(c.adjust.arc_sigma>=0.) || !std::isfinite(c.adjust.arc_sigma))
      throw std::invalid_argument("invalid arc uncertainty");
    c.adjust.capture_cost=a["capture_cost"].as<double>(0.);
    if(!(c.adjust.capture_cost>=0.) || !std::isfinite(c.adjust.capture_cost))
      throw std::invalid_argument("invalid capture cost");
    c.adjust.goal_motion=a["goal_motion"].as<double>(0.);
    c.adjust.goal_preview=a["goal_preview"].as<double>(0.);
    if (!(c.adjust.goal_motion>=0. && c.adjust.goal_preview>=0.) ||
        !std::isfinite(c.adjust.goal_motion+c.adjust.goal_preview))
      throw std::invalid_argument("invalid endpoint motion cost");
    c.adjust.goal_room=a["goal_room"].as<double>(0.);
    if (!std::isfinite(c.adjust.goal_room) || c.adjust.goal_room<0. ||
        !std::isfinite(c.adjust.goal_bearing) || c.adjust.goal_bearing<0.)
      throw std::invalid_argument("invalid endpoint bearing weight");
    c.adjust.tangent_weight=a["tangent_weight"].as<double>(0.);
    c.adjust.continuation_time=a["continuation_time"].as<double>(0.);
    c.adjust.continuation_density=a["continuation_density"].as<double>(0.);
    c.adjust.planar_cost=a["planar_cost"].as<double>(0.);
    c.adjust.planar_response=a["planar_response"].as<double>(0.);
    c.adjust.planar_margin=a["planar_margin"].as<double>(0.);
    c.adjust.surface_density=a["surface_density"].as<double>(0.);
    c.adjust.surface_support=a["surface_support"].as<double>(.75);
    c.adjust.reduce_hypotheses=a["reduce_hypotheses"].as<bool>(false);
    c.adjust.motion_density=a["motion_density"].as<double>(0.);
    c.adjust.motion_spread=a["motion_spread"].as<double>(.24);
    c.adjust.motion_tau=a["motion_tau"].as<double>(.85);
    c.adjust.response_cost=a["response_cost"].as<double>(0.);
    c.adjust.inertia_cost=a["inertia_cost"].as<double>(0.);
    c.adjust.inertia_fraction=a["inertia_fraction"].as<double>(.62);
    c.adjust.inertia_time=a["inertia_time"].as<double>(.82);
    c.adjust.contact_diffusion=a["contact_diffusion"].as<double>(0.);
    c.adjust.onset_band=a["onset_band"].as<double>(0.);
    c.adjust.onset_boost=a["onset_boost"].as<double>(0.);
    c.adjust.flow_speed_limit=c.dynamic_avoidance.max_speed;
    c.adjust.exposure_pair=a["exposure_pair"].as<double>(0.);
    c.adjust.exposure_cost=a["exposure_cost"].as<double>(0.);
    c.adjust.exposure_s=a["exposure_s"].as<double>(0.);
    c.adjust.reversal_cost=a["reversal_cost"].as<double>(0.);
    c.adjust.reversal_tau=a["reversal_tau"].as<double>(.56);
    c.adjust.reversal_resolution=c.dynamic_avoidance.moving_speed;
    c.adjust.speed_spread_cost=a["speed_spread_cost"].as<double>(0.);
    c.adjust.scan_launch_s=a["scan_launch_s"].as<double>(0.);
    c.adjust.scan_footprint=a["scan_footprint"].as<double>(0.);
    c.adjust.contact_band=a["contact_band"].as<double>(0.);
    c.adjust.flow_heading=a["flow_heading"].as<double>(0.);
    c.adjust.axial_density=a["axial_density"].as<double>(0.);
    c.adjust.axial_scale=a["axial_scale"].as<double>(0.);
    c.adjust.broad_density=a["broad_density"].as<double>(0.);
    c.adjust.broad_scale=a["broad_scale"].as<double>(0.);
    c.adjust.contact_cost=a["contact_cost"].as<double>(0.);
    c.adjust.contact_margin=a["contact_margin"].as<double>(.08);
    c.adjust.flow_turn_mix=a["flow_turn_mix"].as<double>(0.);
    c.adjust.trend_gain=a["trend_gain"].as<double>(0.);
    c.adjust.end_cost=a["end_cost"].as<double>(0.);
    c.adjust.bk = a["bk"].as<double>(c.adjust.bk);
    c.adjust.yaw_rate_weight = a["yaw_rate_weight"].as<double>(c.adjust.yaw_rate_weight);
    c.adjust.wheel_quartic=a["wheel_quartic"].as<double>(0.);
    c.adjust.wheel_change=a["wheel_change"].as<double>(0.);
    c.adjust.wheel_regularizer=a["wheel_regularizer"].as<double>(.14);
    c.adjust.proximal=a["proximal"].as<double>(0.);
    c.adjust.steering_epsilon=a["steering_epsilon"].as<double>(.04);
    c.adjust.steering_step=a["steering_step"].as<double>(0.);
    c.adjust.alignment_memory=a["alignment_memory"].as<bool>(false);
    c.adjust.alignment_sync_s=a["alignment_sync_s"].as<double>(0.);
    if (!(c.adjust.alignment_sync_s>=0.) || !std::isfinite(c.adjust.alignment_sync_s))
      throw std::invalid_argument("invalid alignment observer duration");
    c.adjust.alignment_preview=a["alignment_preview"].as<double>(0.);
    c.adjust.alignment_angle=a["alignment_angle"].as<double>(0.);
    c.adjust.alignment_effort=a["alignment_effort"].as<double>(0.);
    if (!(c.adjust.alignment_angle>=0. && c.adjust.alignment_effort>=0.) ||
        !std::isfinite(c.adjust.alignment_angle+c.adjust.alignment_effort))
      throw std::invalid_argument("invalid alignment cost");
    c.adjust.alignment_scale=a["alignment_scale"].as<double>(1.);
    if (!(c.adjust.alignment_scale>0.) || !std::isfinite(c.adjust.alignment_scale))
      throw std::invalid_argument("invalid alignment scale");
    if (!(c.adjust.alignment_preview>=0.) || c.adjust.alignment_preview>c.receding*c.step_time)
      throw std::invalid_argument("invalid alignment preview");
    c.adjust.steering_memory=a["steering_memory"].as<bool>(false);
    c.adjust.turn_slew_linear=a["turn_slew_linear"].as<double>(0.);
    c.adjust.turn_slew_weight = a["turn_slew_weight"].as<double>(0.);
    c.adjust.adaptive_rho_ratio = a["adaptive_rho_ratio"].as<double>(0.);
    c.adjust.solver_max_iter=a["solver_max_iter"].as<int>(c.adjust.solver_max_iter);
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


  if (forward_speed_limit!=0.) throw std::invalid_argument("external speed caps unsupported");
  return NeuPANPlanner(c);
}

// Estimate the area between successive measured velocities. A straight
// interpolation misses the repeated change of acceleration part-way through
// each observation interval. Over many turns the yaw bias can be significant.
// Propagate only the two body rates with bounded jerk and delayed inputs.
// Use the model for the curvature of the interpolant, never for its endpoints.
Vec2 NeuPANPlanner::interpolateFeedback(double dt,int samples,const Vec2& issued) {
  const double h=cfg_.feedback_sample_s;
  const double weight=.5+.5*std::min(1.,h/dt);
  Vec2 mean=wheel_motion_+weight*(measured_motion_-wheel_motion_);
  const Vec3 lag=cfg_.feedback_response_s;
  if (lag.maxCoeff()<=0.) return mean;
  const Vec2 old=older_input_,previous=prior_input_;
  older_input_=previous;
  prior_input_=issued;
  if (!samples) {
    feedback_accel_.setZero();
    return mean;
  }
  const Vec2 jerk(cfg_.dual.linear_jerk,cfg_.dual.angular_jerk);
  const double linear=issued.x()>previous.x() ? lag.x() : lag.y();
  const double rotation=lag.z()>dt ? lag.z()-dt : lag.z();
  Vec2 u=wheel_motion_,integral=Vec2::Zero();
  double t=0.;
  for (int j=1;j<=samples;++j) {
    const double end=j*h;
    while (end-t>1.e-9) {
      double next=end;
      for (double edge:{linear,rotation}) if (edge>t+1.e-9) next=std::min(next,edge);
      const double d=next-t;
      const Vec2 turn=lag.z()>dt ? (t+1.e-9<rotation ? old : previous)
                                 : (t+1.e-9<rotation ? previous : issued);
      const double v=t+1.e-9<linear ? previous.x() : issued.x();
      const Vec2 demand(v,v*(turn.x()>=.001 ? turn.y()/turn.x() : 0.));
      for (int k=0;k<2;++k) {
        const double e=demand[k]-u[k],limit=jerk[k]*d;
        double& a=feedback_accel_[k];
        const double rising=std::max(0.,a*std::copysign(1.,e));
        const double stopping=rising*(d+.5*rising/jerk[k]);
        const double target=std::abs(e)>stopping ? std::copysign(cfg_.max_acce[k],e) : 0.;
        a+=std::clamp(target-a,-limit,limit);
        if (std::abs(e)<2.*limit*d && std::abs(a)<=2.*limit) {
          u[k]=demand[k];a=0.;
        } else {
          u[k]=std::clamp(u[k]+d*a,k==0 ? 0. : -cfg_.max_speed[k],cfg_.max_speed[k]);
        }
      }
      if (u.x()<.001) {u.y()=0.;feedback_accel_.y()=0.;}
      t=next;
    }
    integral+=u;
  }
  // Steering alignment or actuator saturation can invalidate the prediction.
  // Fall back to feedback alone when the endpoint innovation is large.
  for (int k=0;k<2;++k) {
    const double residual=measured_motion_[k]-u[k];
    const double scale=jerk[k]*h*dt;
    const double confidence=std::clamp(1.-std::abs(residual)/scale,0.,1.);
    const double estimate=integral[k]/samples+weight*residual;
    mean[k]+=confidence*(estimate-mean[k]);
    feedback_accel_[k]*=confidence;
  }
  mean.x()=std::max(0.,mean.x());
  return mean;
}

// Cross-check the pose estimate against signed velocity feedback. In crowds
// the submap may contain mostly moving surfaces. A large accumulated mismatch
// should not drag the route along with those surfaces. Keep normal localization
// at full weight for small innovations. No target or obstacle truth enters here.
Vec3 NeuPANPlanner::consistentPose(const Vec3& reported,Info& info) {
  info.control_interval_s=control_interval_;
  if (cfg_.odometry_gate<=0. || !measured_motion_mode_ || command_dt_<=0.) return reported;
  const double h=cfg_.feedback_sample_s;
  const auto& lag=cfg_.feedback_response_s;
  const int grid=feedbackGrid(control_interval_,cfg_.control_period,h,lag);
  const Vec2 issued=WheelFeedback::steeringInput(last_command_,observerCurvature());
  info.feedback_grid_samples=grid;
  if (!wheel_pose_) {
    wheel_pose_=reported;
    previous_wheel_motion_=wheel_motion_=measured_motion_;
    earlier_yaw_rate_=measured_motion_.y();wheel_sample_count_=grid ? 1 : 0;
    prior_input_=older_input_=issued;
    previous_grid_=grid;feedback_accel_.setZero();cut_accel_.setZero();
    feedback_angles_={};
    return reported;
  }
  const double dt=command_dt_;
  const bool stable=grid && grid==previous_grid_;
  previous_grid_=grid;
  const double model_dt=stable ? grid*h : dt;
  // A fitted drive interruption can explain the part of a turn between
  // two feedback samples. Keep its slope estimate separate: it must not
  // alter the normal wheel integral or any of the actuator parameters.
  std::optional<double> cut_rate;
  std::optional<Vec2> fitted_interval;
  if (cfg_.feedback_cut_fit) {
    if (stable) {
      if (!feedback_angles_.valid)
        feedback_angles_.seedRolling(wheel_motion_,measured_motion_,dt,cfg_.dual);
      const Vec2 fit=fitFeedback(wheel_motion_,measured_motion_,older_input_,prior_input_,
          issued,lag,cfg_.max_speed,cfg_.max_acce,cfg_.dual,model_dt,
          grid,cut_accel_,&feedback_angles_);
      if (cfg_.feedback_fit_weight>0.) fitted_interval=fit;
      auto physical=cfg_.dual;
      physical.rolling_steering_limit=physical.steering_limit;
      if (wheel_motion_.x()>.001 && measured_motion_.x()<.001 &&
          std::abs(measured_motion_.y())<1.e-6 &&
          std::abs(wheel_motion_.y())>std::max(cfg_.max_acce.y()*dt,
              physical.rollingCurvature()*wheel_motion_.x())) cut_rate=fit.y();
    } else {cut_accel_.setZero();feedback_angles_={};}
  }
  Vec2 mean=interpolateFeedback(model_dt,stable ? grid : 0,issued);
  // A stop can truncate rotation early in a feedback interval. When the
  // preceding yaw rate already exceeds what its residual forward speed
  // can sustain, extending it to the end of the interval biases the wheel
  // heading and moves the next straight segment sideways. Use the last
  // measured deceleration to estimate only the moving part of this tick.
  if (cfg_.feedback_stop_interpolation && measured_motion_.isZero(1.e-6) &&
      wheel_motion_.x()>.001 && stable) {
    auto physical=cfg_.dual;
    physical.rolling_steering_limit=physical.steering_limit;
    const double dv=previous_wheel_motion_.x()-wheel_motion_.x();
    // Only correct a discontinuity that a bounded angular deceleration
    // cannot explain, and only if stopping is expected in the first
    // velocity sample. Extrapolating a changing deceleration beyond one
    // sample causes large cumulative errors over long rolling turns.
    if (dv>wheel_motion_.x() &&
        dt*(wheel_motion_.x()-.001)<=dv*cfg_.feedback_sample_s &&
        std::abs(wheel_motion_.y())>std::max(cfg_.max_acce.y()*dt,
                                           physical.rollingCurvature()*wheel_motion_.x())) {
      const double moving=std::max(0.,dt*(wheel_motion_.x()-.001)/dv-.5*cfg_.feedback_sample_s);
      const double w=wheel_motion_.y();
      const double dw=std::clamp((w-previous_wheel_motion_.y())/dt,-cfg_.max_acce.y(),cfg_.max_acce.y());
      const double endpoint=std::clamp(w+dw*moving,std::min(w,0.),std::max(w,0.));
      mean.y()=.5*(w+endpoint)*moving/dt;
      info.partial_stop=true;
    }
  }
  if (!stable) wheel_sample_count_=0;
  if (cfg_.feedback_turn_blend>0. && wheel_sample_count_>=3 && !info.partial_stop) {
    const auto rate=stoppedTurnRate(measured_motion_,wheel_motion_,previous_wheel_motion_,
        earlier_yaw_rate_,dt,cfg_.feedback_sample_s,cfg_.dual,cfg_.max_acce);
    if (rate) {
      mean.y()+=cfg_.feedback_turn_blend*(*rate-mean.y());
      info.partial_stop=true;
    }
  }
  if (cut_rate && !info.partial_stop) {
    mean.y()=*cut_rate;
    info.partial_stop=true;
  }
  if (fitted_interval) mean+=cfg_.feedback_fit_weight*(*fitted_interval-mean);
  wheel_sample_count_=grid ? std::min(3,wheel_sample_count_+1) : 0;
  earlier_yaw_rate_=previous_wheel_motion_.y();
  previous_wheel_motion_=wheel_motion_;
  wheel_motion_=measured_motion_;
  // The real platform provides a calibrated map_T_base. Keep the measured
  // steering/velocity history, but never substitute a free-running wheel pose.
  if (cfg_.use_map_pose) {
    wheel_pose_=reported;
    return reported;
  }
  const double da=mean.y()*dt,mid=wheel_pose_->z()+.5*da;
  const double travel=mean.x()*dt*(std::abs(da)>1.e-8 ? std::sin(.5*da)/(.5*da) : 1.);
  const Vec3 step(travel*std::cos(mid),travel*std::sin(mid),da);
  *wheel_pose_+=step;
  const Vec3 prior=*wheel_pose_-std::min(1.,cfg_.odometry_age_s/dt)*step;
  Vec3 innovation=prior-reported;
  innovation.z()=wrapToPi(innovation.z());
  const double radius=cfg_.max_speed.x()*robot_.dt*robot_.T;
  const double mismatch=std::hypot(innovation.head<2>().norm(),radius*innovation.z());
  const double u=std::clamp(mismatch/cfg_.odometry_gate-1.,0.,1.);
  info.feedback_weight=u*u*(3.-2.*u);
  return reported+info.feedback_weight*innovation;
}

Vec2 NeuPANPlanner::forward(const Vec3& reported, const Mat2X& observed,
                            Info& info, HeldDeparture* review) {
  info = Info{};
  const Vec3 state=consistentPose(reported,info);
  info.planning_pose=state;
  // Apply exactly the same rigid pose correction to the scan, including
  // delayed evidence. This preserves every measured body-relative gap.
  Mat2X transformed;
  if (info.feedback_weight>0.) {
    const double angle=state.z()-reported.z();
    Mat22 r;
    r<<std::cos(angle),-std::sin(angle),std::sin(angle),std::cos(angle);
    transformed=(r*(observed.colwise()-reported.head<2>())).colwise()+state.head<2>();
  }
  const Mat2X& points=info.feedback_weight>0. ? transformed : observed;

  // The issued velocity may already be zero while the wheels are still
  // rolling. Brake through the transient, then recheck the original goal
  // radius. If we passed it, resume with the current pose and a fresh
  // nominal. Never mark a moving crossing of the circle as a final stop.

  const bool confirm=isDualAckermann() && measured_motion_mode_;
  // The FW-mini reports signed millimetre/s noise at rest. Require the
  // issued command to be zero and three consecutive stationary samples.
  const bool still=cfg_.use_map_pose ?
      std::abs(measured_motion_.x())<.005 && std::abs(measured_motion_.y())<.01 :
      measured_motion_.isZero(1.e-6);
  const bool settling=confirm && (!last_command_.isZero(1.e-6) || !still);
  // Re-evaluate the spatial and progress tests even after a confirmed stop.
  // The position estimator can still update while the wheels are stationary.
  const bool inside=ipath_.checkArrive(state,!confirm);
  if (confirm && cfg_.goal_deceleration>0. && !ipath_.initialPath().empty()) {
    const double distance=(state.head<2>()-ipath_.initialPath().back().head<2>()).norm();
    const double a=cfg_.goal_deceleration, lag=a*cfg_.goal_response_s;
    // Reserve a reaction interval and aim inside the arrival circle.
    const double free=std::max(0.,distance-.55*cfg_.ipath.arrive_threshold);
    info.goal_speed_cap=std::sqrt(lag*lag+2.*a*free)-lag;
  }
  if (!inside || settling) stationary_goal_samples_=0;
  if (inside || (braking_at_goal_ && settling)) {
    const Vec2 action = emitCommand(robot_.stoppingControl(last_command_), info);
    const bool stationary=inside && !settling && action.cwiseAbs().maxCoeff()<1.e-10;
    stationary_goal_samples_=stationary ? std::min(3,stationary_goal_samples_+1) : 0;
    info.arrive = stationary && (!confirm || stationary_goal_samples_==3);
    braking_at_goal_=confirm;
    info.braking = !info.arrive;
    if (info.braking) {
      info.motion_phase="braking_at_goal";
      info.local_avoidance_reason="waiting_for_standstill";
    }
    return action;
  }
  if (braking_at_goal_) {
    braking_at_goal_=false;
    pan_.reset();
    cur_vel_array_.setZero();
  }


  // Construct the constant-speed arc samples before examining the scan.
  // Only the original endpoint is repeated once the path runs out.
  const auto nom=ipath_.generateNomRefState(state,cur_vel_array_,cfg_.ref_speed);
  if (isDualAckermann() && dual_route_.empty()) {
    for (const auto& p:ipath_.initialPath()) dual_route_.push_back(p.head<2>());
    // A path pointing directly backward from rest has no rolling tangent
    // unless the global planner provided a forward rolling start.
    invalid_start_=std::abs(wrapToPi(nom.ref_s(2,0)-state.z()))>M_PI-cfg_.dual.heading_exit &&
        last_command_.isZero(1.e-6) && measured_motion_.isZero(1.e-6);
  }
  const Vec2& executed=measured_motion_mode_ ? measured_motion_ : last_command_;
  dynamic_clock_+=command_dt_>0. ? command_dt_ : cfg_.step_time;
  const double stamp=std::isfinite(obstacle_stamp_) ? obstacle_stamp_ : dynamic_clock_;
  const Vec2 observer=state.head<2>();
  const auto& prediction=dynamic_prediction_.update(points,stamp,&observer);
  const auto& dynamic=cfg_.dynamic_avoidance;

  info.dynamic_tracks=prediction.moving_tracks;
  info.longitudinal_slew=cfg_.adjust.acceleration_change_weight.x();
  const auto* extra=dynamic.coast_duration>0. ? &prediction.occluded : nullptr;
  WheelFeedback feedback{measured_motion_,previous_wheel_motion_};
  feedback.rolling_curvature=observerCurvature();
  if (cfg_.feedback_cut_fit && cfg_.adjust.alignment_sync_s>0. && wheel_sample_count_>=3 &&
      measured_motion_mode_ && cfg_.odometry_gate>0. && command_dt_>0. &&
      feedback_angles_.valid && feedback_angles_.front.allFinite()) {
    feedback.estimated_front=feedback_angles_.front;
    feedback.estimated_held=feedback_angles_.held;
    feedback.estimate_valid=true;
  }
  const PAN::Output out =
      pan_.forward(nom.nom_s, nom.nom_u, nom.ref_s, nom.ref_us, points,
          cfg_.enforce_command_acceleration ? &last_command_ : nullptr,
          command_dt_ > 0 ? command_dt_ : cfg_.step_time,
          isDualAckermann() ? (measured_motion_mode_ ? &issued_acceleration_ : &applied_acceleration_) : nullptr,
          cfg_.dynamic_avoidance.enabled ? &prediction.velocities : nullptr,scan_age_,
          dynamic.acceleration_preview>0. ? &prediction.speed_growth : nullptr,
          extra,
          &prediction.surfaces,measured_motion_mode_ ? &feedback : nullptr);

  cur_vel_array_ = out.opt_u;

  info.seed_heading=out.seed_heading;
  info.solved = out.solved;
  info.solver_status = out.solver_status;
  info.min_distance = out.min_distance;
  info.stop_distance = out.min_distance;
  if (isDualAckermann()) {
    // Check the full scan including unsampled single-beam A22 returns.
    const auto safety=motionClearance(state,points,dynamic.enabled ? &prediction.velocities : nullptr,
        out.measured_distances,executed,out.opt_u.col(0),cfg_.length,cfg_.width,
        cfg_.collision_threshold,scan_age_,std::min(.5,robot_.T*robot_.dt),

        out.solved && !invalid_start_);
    info.stop_distance=safety.stop_distance;
    info.rear_sweep=safety.rear_sweep;
    info.rear_closing_speed=safety.rear_closing_speed;
    info.rear_separating_points=safety.separating;
  }
  info.opt_s = out.opt_s;
  info.opt_u = out.opt_u;
  info.ref_s = nom.ref_s;
  info.dune_points = out.dune_points;
  info.nrmp_points = out.nrmp_points;
  if (isDualAckermann()) {

    info.ref_us=nom.ref_us;
    info.steering_estimate_valid=feedback.estimate_valid;
    info.steering_estimate_held=feedback.estimated_held;
    info.steering_angles=pan_.nrmp().steeringAngles();
    info.steering_band=pan_.nrmp().observedBand();
    info.steering_aligning=pan_.nrmp().steeringAligning();
    info.steering_synced=pan_.nrmp().steeringSynced();
    info.steering_rolling_sync=pan_.nrmp().rollingSynced();
    info.motion_phase=invalid_start_ ? "await_rolling_path" : "forward_tracking";
    info.heading_error=wrapToPi(nom.ref_s(2,0)-state.z());
    info.jerk_boundary_recovery=pan_.nrmp().jerkBoundaryRecovery();
    const bool stuck=out.solved && info.stop_distance>=cfg_.collision_threshold &&
        std::abs(executed.x())<.01 && std::abs(out.opt_u(0,0))<.01;
    solved_zero_seconds_=stuck ? solved_zero_seconds_+(command_dt_>0.?command_dt_:cfg_.step_time) : 0.;
    info.solved_zero_seconds=solved_zero_seconds_;
  }

  if (review && isDualAckermann() && measured_motion_mode_ && out.solved &&
      !invalid_start_ && dynamic.enabled && review->needsReview(info.stop_distance)) {
    // Use the normal command limiter before checking the actual initial arc.
    // Limit speed without picking a new curvature or manufacturing motion.
    const Vec2 proposal=review->bounded(out.opt_u.col(0));
    const Vec2 cmd=emitCommand(proposal,info);
    info.raw_action=robot_.controlToAction(out.opt_u.col(0));
    if (review->check(state,points,prediction,out.opt_s,robot_.dt,scan_age_,
                      measured_motion_,cmd,cfg_.length,cfg_.width,info.stop_distance,
                      cfg_.feedback_response_s.maxCoeff())) {
      cur_vel_array_.col(0)=last_command_;
      info.motion_phase="proximity_departure";
      info.local_avoidance_reason="proximity_separating";
      return cmd;
    }
    // The latch still holds. Discard the provisional command and its warm start.
    info.stop=info.stop_distance<=cfg_.collision_threshold;
    resetCommandHistory();
    return Vec2::Zero();
  }
  if (info.stop_distance < cfg_.collision_threshold) {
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


  if (invalid_start_) {
    info.braking=true;
    info.local_avoidance_reason="no_forward_start";
    return emitCommand(Vec2::Zero(),info);
  }
  const Vec2 requested=out.opt_u.col(0);
  return emitCommand(requested, info);
}

Vec2 NeuPANPlanner::emitCommand(const Vec2& requested, Info& info) {
  info.raw_action = robot_.controlToAction(requested);
  const Vec2 previous=last_command_;
  Vec2 demand=requested;
  if (info.goal_speed_cap>=0. && demand.x()>info.goal_speed_cap)
    demand*=info.goal_speed_cap/demand.x();
  last_command_ = cfg_.enforce_command_acceleration
      ? limitCommand(demand, last_command_, robot_.max_speed,
                     (robot_.acce_bound / robot_.dt).eval(), command_dt_ > 0 ? command_dt_ : cfg_.step_time)
      : demand.cwiseMax(-robot_.max_speed).cwiseMin(robot_.max_speed);
  if (isDualAckermann()) {
    last_command_(0)=std::max(0.,last_command_(0));
    {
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
  control_interval_=seconds;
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

} // namespace neupan
