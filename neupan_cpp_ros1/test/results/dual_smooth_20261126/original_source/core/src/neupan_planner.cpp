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
        d.heading_exit>=d.heading_enter || d.heading_enter>=std::acos(-1.)/2. ||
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
}

NeuPANPlanner::NeuPANPlanner(const Config& config)
    : cfg_(validated(config)),
      robot_(makeRobot(config)),
      ipath_(robot_, config.ref_speed, config.ipath),
      pan_(robot_, config.dune_checkpoint, config.adjust, config.pan),
      ref_speed_(config.ref_speed),
      cur_vel_array_(Mat2X::Zero(2, config.receding)) {}

NeuPANPlanner NeuPANPlanner::fromYaml(const std::string& yaml_path,
                                      const std::string& checkpoint_override) {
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

  if (const auto p = y["pan"]) {
    c.pan.iter_num = p["iter_num"].as<int>(c.pan.iter_num);
    c.pan.dune_max_num = p["dune_max_num"].as<int>(c.pan.dune_max_num);
    c.pan.iter_threshold = p["iter_threshold"].as<double>(c.pan.iter_threshold);
    c.adjust.max_num = p["nrmp_max_num"].as<int>(c.adjust.max_num);
    c.dune_checkpoint = p["dune_checkpoint"].as<std::string>("");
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

  const InitialPath::NomRef nom = isDualAckermann() ? dualReference(state) :
      ipath_.generateNomRefState(state, cur_vel_array_, ref_speed_);

  const PAN::Output out =
      pan_.forward(nom.nom_s, nom.nom_u, nom.ref_s, nom.ref_us, points,
          cfg_.enforce_command_acceleration ? &last_command_ : nullptr,
          command_dt_ > 0 ? command_dt_ : cfg_.step_time,
          isDualAckermann() ? &applied_acceleration_ : nullptr);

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
  }

  if (out.min_distance < cfg_.collision_threshold) {
    info.raw_action = robot_.controlToAction(out.opt_u.col(0));
    info.stop = true;
    // Collision stop is an explicitly reported emergency, not a normal ramp.
    last_command_ = robot_.stoppingControl(last_command_);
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
  return robot_.controlToAction(last_command_);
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
  if (reset_command) {last_command_.setZero();previous_applied_.setZero();applied_acceleration_.setZero();}
  clearDualPath();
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
  }
  const size_t last=dual_route_.size()-2;
  const Vec2 xy=state.head<2>();
  const auto angle=[&](size_t i) {const Vec2 v=dual_route_[i+1]-dual_route_[i];return std::atan2(v.y(),v.x());};
  const auto sharp=[&](size_t i) {return i<last && std::abs(wrapToPi(angle(i+1)-angle(i)))>=d.corner_angle;};
  // Do not silently skip an unsmoothed corner by jumping the nearest-point index.
  while (dual_phase_==DualPhase::Drive && dual_segment_<last && !sharp(dual_segment_)) {
    const Vec2 a=dual_route_[dual_segment_],b=dual_route_[dual_segment_+1],v=b-a;
    const double fraction=(xy-a).dot(v)/v.squaredNorm();
    if (fraction<.999 && (xy-b).norm()>d.corner_stop_distance) break;
    ++dual_segment_;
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
  const bool early_handover=rotation_clearance_known_ && std::abs(last_command_(0))<.02 &&
      corner_distance<d.corner_handover_distance;
  const bool at_corner=sharp(dual_segment_) && (corner_distance<d.corner_stop_distance+.01 || early_handover);
  if (dual_phase_==DualPhase::Drive && (at_corner || std::abs(wrapToPi(desired-state(2)))>d.heading_enter)) {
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
  const bool stopped=std::abs(last_command_(0))<.003 && std::abs(last_command_(1))<.008;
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
