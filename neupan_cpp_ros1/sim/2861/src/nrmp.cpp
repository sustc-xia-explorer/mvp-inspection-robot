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

#include "neupan/nrmp.hpp"
#include "neupan/stage_timing.hpp"

#include <cmath>
#include <cstdlib>
#include <stdexcept>
#ifdef NEUPAN_STAGE_TIMING
#include <cstdio>
#endif

namespace neupan {

namespace {
// real inf in the bounds makes the v1.0 duality-gap
// termination check produce NaN and the solver never reports Solved.
constexpr double kInf = OSQP_INFTY;

void validateSolverParams(const NRMPParams& p,const Robot& robot) {
  if (!p.lag_s.allFinite() || p.lag_s.minCoeff()<0. || p.lag_s.maxCoeff()>.3 ||
      !(p.end_cost>=0.) || !std::isfinite(p.tangent_weight) || p.tangent_weight<0. || !(p.goal_cost>=0.)) throw std::invalid_argument("invalid internal model");
  if (p.solver_max_iter<=0) throw std::invalid_argument("solver_max_iter must be positive");
  if (!std::isfinite(p.adaptive_rho_ratio) || (p.adaptive_rho_ratio!=0. && p.adaptive_rho_ratio<=1.))
    throw std::invalid_argument("adaptive_rho_ratio must be zero or greater than one");
  if (!p.acceleration_change_weight.allFinite() || (p.acceleration_change_weight.array()<0.).any())
    throw std::invalid_argument("acceleration_change_weight must be finite and nonnegative");
  if (!std::isfinite(p.coast_cost) || p.coast_cost<0. ||
      !std::isfinite(p.coast_time) || !(p.coast_time>0.))
    throw std::invalid_argument("invalid coast model");
  if (!std::isfinite(p.continuation_time) || p.continuation_time<0. ||
      !std::isfinite(p.continuation_density) || p.continuation_density<0.)
    throw std::invalid_argument("invalid terminal occupancy cost");
  if (!std::isfinite(p.surface_density) || p.surface_density<0. ||
      !std::isfinite(p.planar_response) || p.planar_response<0. ||
      (p.planar_response>0. && !(p.planar_cost>0. && p.contact_margin>0.)) ||
      !std::isfinite(p.planar_cost+p.planar_margin) || p.planar_cost<0. || p.planar_margin<0. ||
      (p.planar_cost>0. && !(p.reversal_resolution>0. && p.planar_margin>0. && p.surface_support>0.)) ||
      !std::isfinite(p.motion_density) || p.motion_density<0. ||
      !std::isfinite(p.motion_spread) || p.motion_spread<0. ||
      !std::isfinite(p.motion_tau) || !(p.motion_tau>0.) ||
      !std::isfinite(p.inertia_cost) || p.inertia_cost<0. ||
      !std::isfinite(p.inertia_time) || !(p.inertia_time>0.) ||
      !std::isfinite(p.inertia_fraction) || p.inertia_fraction<0. || p.inertia_fraction>=1. ||
      (p.inertia_cost>0. && !(p.contact_cost>0.)) ||
      !std::isfinite(p.contact_diffusion) || p.contact_diffusion<0. ||
      (p.contact_diffusion>0. && !(p.contact_cost>0.)) ||
      !std::isfinite(p.contact_band) || p.contact_band<0. ||
      !std::isfinite(p.scan_footprint) || p.scan_footprint<0. ||
      !std::isfinite(p.scan_launch_s) || p.scan_launch_s<0. ||
      (p.scan_launch_s>0. && !(p.reversal_resolution>0. && p.scan_footprint>0.)) ||
      !std::isfinite(p.speed_spread_cost) || p.speed_spread_cost<0. ||
      (p.speed_spread_cost>0. && !(p.steering_memory && p.alignment_preview>0.)) ||
      !(p.reversal_cost>=0.) || !std::isfinite(p.reversal_cost) ||
      (p.reversal_cost>0. && (!(p.reversal_tau>0. && p.reversal_resolution>0. &&
        p.contact_cost>0.) || !std::isfinite(p.reversal_tau+p.reversal_resolution))) ||
      !std::isfinite(p.exposure_cost+p.exposure_s) ||
      !(p.exposure_pair>=0. && p.exposure_pair<=1.) ||
      !std::isfinite(p.onset_boost) || p.onset_boost<0. ||
      !(std::isfinite(p.onset_band) && p.onset_band>=0.) ||
      (p.onset_boost>0. && !(p.flow_speed_limit>p.reversal_resolution &&
        p.reversal_resolution>0. && std::isfinite(p.flow_speed_limit))) ||
      (p.exposure_pair>0. && !(p.reversal_resolution>0. && p.exposure_cost>0.)) ||
      p.exposure_cost<0. || p.exposure_s<0. ||
      (p.exposure_cost>0. && !(p.exposure_s>0. && p.contact_cost>0.)) ||
      !std::isfinite(p.flow_heading) || p.flow_heading<0. ||
      !std::isfinite(p.axial_density) || p.axial_density<0. ||
      !std::isfinite(p.axial_scale) || p.axial_scale<0. ||
      (p.axial_density>0. && !(p.axial_scale>0.)) ||
      !std::isfinite(p.broad_density) || p.broad_density<0. ||
      !std::isfinite(p.broad_scale) || p.broad_scale<0. ||
      (p.broad_density>0. && !(p.broad_scale>0.)) ||
      !std::isfinite(p.contact_cost) || p.contact_cost<0. ||
      !std::isfinite(p.contact_margin) || p.contact_margin<0. ||
      !std::isfinite(p.flow_turn_mix) || p.flow_turn_mix<0. || p.flow_turn_mix>1. ||
      (p.flow_turn_mix>0. && !(p.contact_cost>0.)) ||
      !std::isfinite(p.trend_gain) || p.trend_gain<0. ||
      !std::isfinite(p.surface_support) || !(p.surface_support>0.))
    throw std::invalid_argument("invalid surface cost");
  if (!std::isfinite(p.yaw_rate_weight) || p.yaw_rate_weight < 0.)
    throw std::invalid_argument("adjust.yaw_rate_weight must be finite and nonnegative");
  if (!p.response_weight.allFinite() || p.response_weight.minCoeff()<0. ||
      p.response_weight.maxCoeff()>1.)throw std::invalid_argument("invalid finite response");
  if (!p.inertia_blend.allFinite() || p.inertia_blend.minCoeff()<0. ||
      p.inertia_blend.maxCoeff()>1. || (p.feedback_dynamics && p.inertia_blend.maxCoeff()>0.))
    throw std::invalid_argument("invalid motion response blend");
  if (!(p.extent_variance>=0.) || !std::isfinite(p.extent_variance) ||
      !(p.tracking_scale>=0.) || !std::isfinite(p.tracking_scale) ||
      (p.tracking_scale>0. && p.q_s.x()!=p.q_s.y()))
    throw std::invalid_argument("robust XY loss requires equal position weights");
  if(!p.rate_rollout.allFinite() || p.rate_rollout.minCoeff()<0. ||
     p.rate_rollout.maxCoeff()>1. || !std::isfinite(p.response_cost) || p.response_cost<0. ||
     (p.response_cost>0. && (!(p.contact_cost>0.) || !(p.contact_margin>0.) ||
       !(robot.acce_bound.x()>0.))) ||
     ((p.rate_rollout.maxCoeff()>0. || p.response_cost>0. || p.planar_response>0.) &&
     (!p.rate_delays.allFinite() || p.rate_delays.minCoeff()<0. ||
      p.rate_delays.maxCoeff()>robot.dt || !(robot.dual.linear_jerk>0.) ||
      !(robot.dual.angular_jerk>0.))))
    throw std::invalid_argument("invalid actuator forecast");
  if(!std::isfinite(p.proximal) || p.proximal<0.)
    throw std::invalid_argument("invalid proximal coefficient");
  if(!std::isfinite(p.steering_step) || p.steering_step<0. ||
     !std::isfinite(p.steering_epsilon) || !(p.steering_epsilon>0.) ||
     (p.steering_step>0. && !p.steering_memory))
    throw std::invalid_argument("invalid initial wheel movement cost");
  if(p.alignment_memory && !p.steering_memory)
    throw std::invalid_argument("alignment needs steering state estimation");
  if (!std::isfinite(p.wheel_quartic) || p.wheel_quartic<0. ||
      (p.wheel_quartic>0. && (!(p.wheel_change>0.) || !(robot.dual.steering_rate>0.))))
    throw std::invalid_argument("invalid wheel quartic parameters");
  if (!std::isfinite(p.wheel_change) || p.wheel_change<0. ||
      !std::isfinite(p.wheel_regularizer) || !(p.wheel_regularizer>0.))
    throw std::invalid_argument("invalid wheel change parameters");
  if (!std::isfinite(p.turn_slew_linear) || p.turn_slew_linear<0. ||
      (p.turn_slew_linear>0. && !(p.turn_slew_weight>0.)))
    throw std::invalid_argument("invalid linear steering slew penalty");
  if (!std::isfinite(p.turn_slew_weight) || p.turn_slew_weight<0.)
    throw std::invalid_argument("adjust.turn_slew_weight must be finite and nonnegative");
  if (!std::isfinite(p.solver_eps) || p.solver_eps <= 0. || p.solver_eps > 1.e-4)
    throw std::invalid_argument("adjust.solver_eps must be in (0, 1e-4]");
  if (p.compact_qp && (!std::isfinite(p.ro_obs) || p.ro_obs <= 0.))
    throw std::invalid_argument("compact_qp requires a positive finite ro_obs");
}
}

NRMP::NRMP(const Robot& robot, const NRMPParams& params)
    : robot_(robot), p_(params), T_(robot.T), M_(params.max_num) {
  validateSolverParams(p_,robot_);
  off_u_ = 3 * (T_ + 1);
  off_d_ = off_u_ + 2 * T_;
  off_e_ = off_d_ + T_;
  nz_ = off_e_ + M_ * T_;

  // rows: init eq (3) | dynamics (3T) | speed (2T) | first step (2) | acce (2(T-1)) |
  //       d box (T) | avoidance (M*T) | optional e >= 0 (M*T)
  nc_ = 3 + 3 * T_ + 2 * T_ + 2 * T_ + T_ + (p_.compact_qp ? 1 : 2) * M_ * T_;
  if (robot_.kinematics==Kinematics::DualAckermann) nc_+=4*T_+2*(T_-1);

  if (p_.check_jerk_horizon && robot_.kinematics==Kinematics::DualAckermann) nc_+=10;
  for (int r=0;r<2;++r) {
    if (p_.acceleration_change_weight(r)>0.) {
      off_a_[r]=nz_;
      nz_+=T_; nc_+=T_;
    }
  }
  if (steeringSlew()>0.) { ++nz_; nc_+=p_.turn_slew_linear>0.?3:2; }
  resizeProblem();
}

void NRMP::resizeProblem() {
  P_.resize(nz_, nz_);
  A_.resize(nc_, nz_);
  q_.resize(nz_);
  lb_.resize(nc_);
  ub_.resize(nc_);
}

NRMP::~NRMP() = default;
NRMP::NRMP(NRMP&&) = default;
NRMP& NRMP::operator=(NRMP&&) = default;

Vec2 NRMP::steeringBand(const Vec2* before,double dt) const {
  if (p_.steering_memory && dt>0.) return steering_.reachable(robot_.dual,dt+alignment_time_);
  return p_.angleBand(robot_.dual,before,dt);
}

void NRMP::updateParams(const NRMPParams& params) {
  *this=NRMP(robot_,params);
}

void NRMP::buildFaFb(const std::vector<Mat>& mu_list,
                     const std::vector<Mat2X>& lam_list,
                     const std::vector<Mat2X>& point_list,
                     std::vector<Mat>& fa_list, std::vector<Vec>& fb_list) const {
  fa_list.assign(T_, Mat::Zero(M_, 2));
  fb_list.assign(T_, Vec::Zero(M_));

  if (mu_list.empty() && robot_.kinematics==Kinematics::DualAckermann) {
    fa_list.clear();fb_list.clear();return;
  }
  if (mu_list.empty()) return;

  for (int t = 0; t < T_; ++t) {
    const Mat& mu = mu_list[t + 1];
    const Mat2X& lam = lam_list[t + 1];
    const Mat2X& pts = point_list[t + 1];

    const int pn = std::min<int>(static_cast<int>(mu.cols()), M_);
    for (int k = 0; k < pn; ++k) {
      fa_list[t].row(k) = lam.col(k).transpose();
      fb_list[t](k) = lam.col(k).dot(pts.col(k)) + mu.col(k).dot(robot_.h);
    }
    // Upstream pads missing rows with the closest point's constraint.
    for (int k = pn; k < M_; ++k) {
      fa_list[t].row(k) = fa_list[t].row(0);
      fb_list[t](k) = fb_list[t](0);
    }
  }
}

void NRMP::assemble(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
                    const Vec& ref_us, const std::vector<Mat>& fa_list,
                    const std::vector<Vec>& fb_list,
                    const Vec2* applied_command, double command_dt,
                    const Vec2* applied_acceleration,const WheelFeedback* feedback,const Density* density) {
  const auto dock=p_.dock(robot_,nom_s.col(0),ref_s,ref_us);
  jerk_boundary_recovery_=false;
  Vec3 qs = p_.stateMetric();
  // Python Robot.C0_cost for omni tracks position only, not body yaw.
  if (robot_.kinematics == Kinematics::Omni) qs(2) = 0.0;

  // ---- Hessian P (diagonal) and gradient q ----
  // cvxpy objective J(z) = z' Q z + c' z; OSQP form 0.5 z' P z + q' z with
  // Exact variable substitution s = z + origin, without rotating axes.
  // Otherwise a large map origin (or accumulated unwrapped heading)
  // can dominate OSQP's relative stopping tolerance near zero speed.
  Vec3 origin=Vec3::Zero();
  if (p_.relative_state_qp) origin=nom_s.col(0);
  // P = 2 Q. Terms: ||q_s .* s - q_s .* ref_s||^2, ||p_u u_v - p_u ref_us||^2,
  // 0.5 bk ||s - nom_s||^2, -eta sum(d), 0.5 ro_obs ||e||^2.
  std::vector<Eigen::Triplet<double>> pTrip;
  pTrip.reserve(nz_);
  q_.setZero();

  for (int t = 0; t <= T_; ++t) {
    if (robot_.kinematics==Kinematics::DualAckermann)
      qs.z()=p_.headingNorm(ref_us(std::max(0,t-1)));
    for (int r = 0; r < 3; ++r) {
      const int j = 3 * t + r;
      const double terminal=r==2 ? 0. :
          (t==T_ ? p_.end_cost : 0.) + (t && ref_us(t-1)==0. ? dock.position : 0.);
      if(r<2 && p_.tracking_scale>0.) {
        const double w=(qs(r)*qs(r)+terminal)*
            p_.positionSlope((nom_s.col(t)-ref_s.col(t)).head<2>().squaredNorm());
        pTrip.emplace_back(j,j,2.*w+p_.bk);
        q_(j)=-2.*w*(ref_s(r,t)-origin(r))-p_.bk*(nom_s(r,t)-origin(r));
        continue;
      }
      const double bearing=(r==2 && t && ref_us(t-1)==0.) ? dock.angle : 0.;
      pTrip.emplace_back(j, j, 2.0 * (qs(r)*qs(r)+terminal+bearing) + p_.bk);
      q_(j)=-2.*terminal*(ref_s(r,t)-origin(r));
      if (bearing>0.) q_(j)-=2.*bearing*(dock.target-origin(r));
      const double gamma_a = qs(r) * (ref_s(r, t)-origin(r));
      q_(j) += -2.0 * qs(r) * gamma_a - p_.bk * (nom_s(r, t)-origin(r));
    }
  }
  if (p_.along_track>0. || p_.cross_track>0. || p_.turn_tracking>0.) {
    for (int t=1;t<=T_;++t) {
      const auto z=p_.pathLoss(ref_s,t,nom_s.col(t).head<2>());
      const Vec2 base=(nom_s.col(t)-origin).head<2>();
      q_.segment<2>(3*t)+=z.grad-z.hess*base;
      for (int row=0;row<2;++row)
        for (int col=row;col<2;++col)
          pTrip.emplace_back(3*t+row,3*t+col,z.hess(row,col));
    }
  }
  if (p_.goal_room>0.) {
    for(int t=1;t<=T_;++t) {
      Vec3 j=Vec3::Zero();
      const double e=ref_us(t-1)==0. ? dock.residual(nom_s.col(t),ref_s.col(t).head<2>(),&j) : 0.;
      const Vec3 base=nom_s.col(t)-origin;
      for(int r=0;r<3;++r) {
        for(int k=r;k<3;++k)
          pTrip.emplace_back(3*t+r,3*t+k,dock.room*j[r]*j[k]);
        q_(3*t+r)+=dock.room*j[r]*(e-j.dot(base));
      }
    }
  }
  if (p_.coast_cost>0.) {
    // The residual is a two-pose linear extrapolation to a stationary
    // sample. Keep the upper-triangular Hessian pattern including zero
    // entries as the endpoint enters/leaves the look-ahead window.
    const double h=p_.coast_time/robot_.dt;
    for(int t=1;t<=T_;++t) {
      const Vec2 d=p_.coastPoint(nom_s,t,robot_.dt)-ref_s.col(t).head<2>();
      const double weight=ref_us(t-1)==0. ? 2.*p_.coast_cost*p_.positionSlope(d.squaredNorm()):0.;
      for(int k=0;k<2;++k) {
        const int j=3*t+k;
        const double target=ref_s(k,t)-origin(k);
        pTrip.emplace_back(j-3,j-3,weight*h*h);
        pTrip.emplace_back(j-3,j,-weight*h*(1.+h));
        pTrip.emplace_back(j,j,weight*(1.+h)*(1.+h));
        q_(j-3)+=weight*h*target;
        q_(j)-=weight*(1.+h)*target;
      }
    }
  }
  if (p_.hasOccupancyCost()) {
    // Insert all three upper-triangular entries even at zero support.
    // The cached OSQP problem has a constant sparsity pattern.
    for (int k=0;k<T_;++k) {
      const int j=3*(k+1);
      const DensityCost term=density ? density->at(k) : DensityCost{};
      const Vec2 base=nom_s.col(k+1).head<2>()-origin.head<2>();
      for (int a=0;a<2;++a) for (int b=a;b<2;++b)
        pTrip.emplace_back(j+a,j+b,term.hessian(a,b));
      q_.segment<2>(j)+=term.gradient-term.hessian*base;
      if(p_.axial_density>0. || p_.flow_heading>0. || p_.scan_footprint>0.) {
        const Vec3 offset=nom_s.col(k+1)-origin;
        for(int a=0;a<3;++a)for(int b=a;b<3;++b)
          pTrip.emplace_back(j+a,j+b,term.axis_hess(a,b));
        q_.segment<3>(j)+=term.axis_grad-term.axis_hess*offset;
      }
    }
    if (p_.hasContinuation()) {
      // For S = [-h I, (1+h) I], expand .5*(Sx-b)' H (Sx-b)+g'(Sx-b).
      // The projected point and the observations use the same world frame.
      const double h=p_.continuation_time/robot_.dt;
      const double a[2]={-h,1.+h};
      const DensityCost term=density ? density->at(T_) : DensityCost{};
      const Vec2 base=p_.extrapolate(nom_s,T_,robot_.dt)-origin.head<2>();
      for(int i=0;i<2;++i) {
        const int first=3*(T_-1+i);
        q_.segment<2>(first)+=a[i]*(term.gradient-term.hessian*base);
        for (int j=i;j<2;++j) for (int r=0;r<2;++r) for (int c=i==j?r:0;c<2;++c)
          pTrip.emplace_back(first+r,3*(T_-1+j)+c,a[i]*a[j]*term.hessian(r,c));
      }
    }
  }
  for (int t = 0; t < T_; ++t) {
    const int jv = off_u_ + 2 * t;
    const Vec2 terminal_motion=p_.stopWeights(robot_,ref_us,t);
    if(t && p_.speed_spread_cost>0.) {
      const double w=p_.spreadWeight(t,ref_us);
      // One sparse outer product per term, even when w vanishes.
      pTrip.emplace_back(off_u_,off_u_,w);
      pTrip.emplace_back(off_u_,jv,-w);
      pTrip.emplace_back(jv,jv,w);
    }
    pTrip.emplace_back(jv, jv, 2.0 * p_.p_u * p_.p_u+terminal_motion.x());
    // A control-difference cost alone makes it cheap to sustain a large
    // yaw rate once the optimizer reaches it. Penalize that angular motion
    // inside the QP. Omega is not a yaw rate for the omni control model.
    pTrip.emplace_back(jv + 1, jv + 1,
                       robot_.kinematics == Kinematics::DualAckermann ? p_.yaw_rate_weight+terminal_motion.y() : 0.);
    q_(jv) = -2.0 * p_.p_u * (p_.p_u * ref_us(t));
    if (p_.capture_cost>0.) {
      const double v=nom_u(0,t);
      const auto term=p_.capture(robot_,ref_us,ref_s,nom_s.col(0),t,v);
      pTrip.emplace_back(jv,jv,term.hess);
      q_(jv)+=term.grad-term.hess*v;
    }
    if(center_.cols()) {
      pTrip.emplace_back(jv,jv,p_.proximal);
      pTrip.emplace_back(jv+1,jv+1,p_.proximal);
      q_.segment<2>(jv)-=p_.proximal*center_.col(t);
    }
  }
  for (int t = 0; t < T_; ++t) {
    const int jd = off_d_ + t;
    pTrip.emplace_back(jd, jd, 0.0);
    q_(jd) = -p_.eta;
  }
  for (int j = off_e_; j < off_e_+M_*T_; ++j) pTrip.emplace_back(j, j, p_.ro_obs);

  if (drive_penalty_>0.)
    pTrip.emplace_back(off_u_,off_u_,drive_penalty_);
  // Penalize control changes, including the first command relative to actual
  // execution. Only upper-triangular Hessian entries are passed to OSQP.
  for (int r = 0; r < 2; ++r) {
    const double weight = p_.control_change_weight(r);
    if (weight <= 0.0) continue;
    const int first = off_u_+r;
    pTrip.emplace_back(first, first, weight);
    q_(first) -= weight*(applied_command ? (*applied_command)(r) : 0.0);
    for (int t = 1; t < T_; ++t) {
      const int now = off_u_+2*t+r, before = now-2;
      pTrip.emplace_back(now, now, weight);
      pTrip.emplace_back(before, before, weight);
      pTrip.emplace_back(before, now, -weight);
    }
  }

  if (robot_.kinematics==Kinematics::DualAckermann && p_.wheel_change>0.) {
    for(int side:{-1,1}) for (int k=0;k<T_;++k) {
      const int first=off_u_+2*k;
      const Vec2 left=k ? Vec2(nom_u.col(k-1)) :
                     (applied_command ? *applied_command : Vec2::Zero());
      Vec2 a,b;
      double bias=p_.orientation(nom_u.col(k),robot_.dual,side,&a)-
                  p_.orientation(left,robot_.dual,side,&b);
      // Match the local derivative with a PSD quadratic model. The
      // elapsed command interval is distinct from the prediction grid.
      const double h=(!k && command_dt>0.) ? command_dt:robot_.dt;
      const double weight=p_.wheel_quartic>0. ?
          p_.wheelSlope(bias,robot_.dual.steering_rate*h) : .5*p_.wheel_change;
      bias-=a.dot(nom_u.col(k));
      if (k)bias+=b.dot(left);
      // Upper triangle of the Gauss-Newton Hessian, including cross
      // terms between drive and yaw and between successive controls.
      for(int j=0;j<2;++j) {
        q_(first+j)+=weight*bias*a[j];
        if(k)q_(first+j-2)-=weight*bias*b[j];
        for(int m=0;m<2;++m) {
          if(k)pTrip.emplace_back(first+j-2,first+m,-weight*b[j]*a[m]);
          if(m<j)continue;
          pTrip.emplace_back(first+j,first+m,weight*a[j]*a[m]);
          if(k)pTrip.emplace_back(first+j-2,first+m-2,weight*b[j]*b[m]);
        }
      }
    }
  }
  if (robot_.kinematics==Kinematics::DualAckermann && p_.steering_step>0.) {
    // Both front wheels have the same fixed coefficient. Rear target
    // angles are mirrored. Only the first, anchored motion is charged.
    const double w=.5*p_.steering_step;
    for(int i=0;i<2;++i) {
      Vec2 jac;
      const double e=p_.stepAngle(nom_u.col(0),robot_.dual,2*i-1,steering_.angles[i],&jac);
      q_.segment<2>(off_u_)+=w*(e-jac.dot(nom_u.col(0)))*jac;
      for(int r=0;r<2;++r)for(int c=r;c<2;++c)
        pTrip.emplace_back(off_u_+r,off_u_+c,w*jac[r]*jac[c]);
    }
  }
  // Use explicit acceleration variables only for penalized axes. Eliminating
  // these variables would multiply the first diagonal by O(1/h^2) and can
  // spoil conditioning at low speeds with several active steering limits.
  for (int r=0;r<2;++r) {
    if (off_a_[r]<0) continue;
    const double weight=p_.acceleration_change_weight(r);
    const double accel=applied_acceleration ? (*applied_acceleration)(r) : 0.;
    q_(off_a_[r])=-weight*accel;
    for (int t=0;t<T_;++t) {
      const int idx=off_a_[r]+t;
      pTrip.emplace_back(idx,idx,t+1<T_ ? 2.*weight : weight);
      if (t) pTrip.emplace_back(idx-1,idx,-weight);
    }
  }
  P_.setZero();
  if (steeringSlew()>0.) {
    pTrip.emplace_back(nz_-1,nz_-1,steeringSlew());
    q_(nz_-1)=p_.turn_slew_linear;
  }
  P_.setFromTriplets(pTrip.begin(), pTrip.end());

  // ---- Constraints ----
  std::vector<Eigen::Triplet<double>> aTrip;
  aTrip.reserve(20 * T_ + 6 * M_ * T_);
  int row = 0;

  // init: s_0 == nom_s[:, 0]
  for (int r = 0; r < 3; ++r) {
    aTrip.emplace_back(row, r, 1.0);
    lb_(row) = ub_(row) = nom_s(r, 0)-origin(r);
    ++row;
  }

  // dynamics: A_t s_t + B_t u_t - s_{t+1} == -C_t
  RateForecast response(robot_,p_,feedback,command_dt);
  for (int t = 0; t < T_; ++t) {
    Mat33 A;
    Mat32 B;
    Vec3 C;
    const Vec2 last=applied_command ? *applied_command : Vec2::Zero();
    MotionKernel kernel(t,robot_.dt,p_,last,feedback);
    kernel.responseModel(t,robot_,p_,feedback,command_dt);
    kernel.linearizeResponse(nom_u,t);
    if(response.enabled) {
      // Sequential affine defect correction at the nominal control.
      // Keep the transport Jacobian in the subproblem, then recompute
      // the finite-rate residual before the next convexification.
      const Vec2 transport=kernel.motion(nom_u,t);
      const Vec2 old=t?Vec2(nom_u.col(t-1)):last;
      kernel.constant+=response.mix(robot_,p_,old,nom_u.col(t),transport)-transport;
    }
    robot_.linearize(nom_s.col(t),kernel.motion(nom_u,t),A,B,C);
    C+=B*kernel.constant;
    if (p_.relative_state_qp) C+=A*origin-origin;

    for (int r = 0; r < 3; ++r) {
      // Keep a fixed sparsity pattern: insert all entries that can ever be
      // nonzero for either model, even when currently zero.
      aTrip.emplace_back(row, 3 * t + r, A(r, r));
      if (r < 2) aTrip.emplace_back(row, 3 * t + 2, A(r, 2));
      for (int k=0;k<2;++k) {
        aTrip.emplace_back(row,off_u_+2*t+k,B(r,k)*kernel.current[k]);
        if (t && (p_.feedback_dynamics || p_.lag_s[k]>0. || p_.inertia_blend[k]>0.))
          aTrip.emplace_back(row,off_u_+2*(t-1)+k,B(r,k)*kernel.previous[k]);
        if (t>=2 && (p_.feedback_dynamics || p_.inertia_blend[k]>0.))
          aTrip.emplace_back(row,off_u_+2*(t-2)+k,B(r,k)*kernel.second[k]);
      }
      aTrip.emplace_back(row, 3 * (t + 1) + r, -1.0);
      lb_(row) = ub_(row) = -C(r);
      ++row;
    }
  }

  // speed box: |u| <= max_speed
#ifdef NEUPAN_STAGE_TIMING
  if (!timing::iterations.empty()) timing::iterations.back().first_speed_row=row;
#endif
  for (int t = 0; t < T_; ++t) {
    for (int r = 0; r < 2; ++r) {
      aTrip.emplace_back(row, off_u_ + 2 * t + r, 1.0);
      lb_(row) = -robot_.max_speed(r);
      ub_(row) = robot_.max_speed(r);
      if (robot_.kinematics==Kinematics::DualAckermann && r==0) {
        lb_(row)=0.;
        if (dual_spin_) ub_(row)=0.;
      }
      ++row;
    }
  }

  // Anchor the first control to the last applied command, not the nominal's
  // first column (which changes during PAN iterations). Keep two rows present
  // in legacy reference solves too, with inactive bounds.
  int boundary_recovery[2]={0,0};
  // OSQP can finish at a point slightly outside an active row. A residual
  // in the first speed is amplified when carried into the next acceleration.
  // Reserve a small part of the future jerk budget for that error. No
  // current speed, acceleration, jerk, or steering constraint is relaxed.
  const auto jerkStep=[&](double jerk) {
    const double step=jerk*command_dt*command_dt;
    return step-std::min(.05*step,8.*p_.solver_eps);
  };
  if (robot_.kinematics==Kinematics::DualAckermann && applied_command && applied_acceleration) {
    for (int r=0;r<2;++r) {
      const double lower=r==0 ? 0. : -robot_.max_speed(1);
      const double upper=r==0 && dual_spin_ ? 0. : robot_.max_speed(r);
      const double jerk=r==0 ? robot_.dual.command_linear_jerk : robot_.dual.command_angular_jerk;
      double slow=(*applied_command)(r),fast=slow;
      double decel=std::min(0.,(*applied_acceleration)(r));
      double accel=std::max(0.,(*applied_acceleration)(r));
      for (int t=0;t<T_;++t) {
        const double dt=t==0 && command_dt>0. ? command_dt : robot_.dt;
        decel=std::min(0.,decel+jerk*dt);slow+=decel*dt;
        accel=std::max(0.,accel-jerk*dt);fast+=accel*dt;
        // Even slewing acceleration toward zero as fast as allowed would
        // leave the speed domain. That measured state has no jerk-feasible
        // continuation (possibly only at a LATER prediction step).
        if (slow<lower-1e-8) {boundary_recovery[r]=-1;break;}
        if (fast>upper+1e-8) {boundary_recovery[r]=1;break;}
      }
    }
    // A zero forward speed also requires zero yaw rate inside the rolling
    // curvature cone. Recover both channels together, rather than forcing a
    // tiny reverse yaw rate while the forward channel is already saturated.
    if (boundary_recovery[0]<0 && !dual_spin_ &&
        (*applied_command)(0)<=(robot_.acce_bound(0)/robot_.dt)*(command_dt>0. ? command_dt : robot_.dt))
      boundary_recovery[1]=2;
  }
  for (int r = 0; r < 2; ++r) {
    aTrip.emplace_back(row, off_u_ + r, 1.0);
    const double delta = (robot_.acce_bound(r) / robot_.dt) *
        (command_dt > 0.0 ? command_dt : robot_.dt);
    lb_(row) = applied_command ? (*applied_command)(r) - delta : -kInf;
    ub_(row) = applied_command ? (*applied_command)(r) + delta : kInf;
    if (robot_.kinematics==Kinematics::DualAckermann && applied_command && applied_acceleration) {
      const double dt=command_dt>0. ? command_dt : robot_.dt;
      const double jerk=r==0 ? robot_.dual.command_linear_jerk : robot_.dual.command_angular_jerk;
      const double a=(*applied_acceleration)(r);
      if (boundary_recovery[r]) {
        const double boundary=boundary_recovery[r]==2 ? 0. : boundary_recovery[r]<0 ? (r==0 ? 0. : -robot_.max_speed(1)) :
            (r==0 && dual_spin_ ? 0. : robot_.max_speed(r));
        // Speed and acceleration limits take priority while recovering from
        // this externally imposed state. Retain curvature/wheel constraints;
        // relax only this component's jerk rows and expose the exception.
        const double target=std::clamp(boundary,lb_(row),ub_(row));
        lb_(row)=ub_(row)=target;jerk_boundary_recovery_=true;
      } else {
        lb_(row)=std::max(lb_(row),(*applied_command)(r)+(a-jerk*dt)*dt);
        ub_(row)=std::min(ub_(row),(*applied_command)(r)+(a+jerk*dt)*dt);
      }
    }
    ++row;
  }

  // acceleration box: |u_{t+1} - u_t| <= max_acce * dt
  for (int t = 0; t + 1 < T_; ++t) {
    for (int r = 0; r < 2; ++r) {
      aTrip.emplace_back(row, off_u_ + 2 * (t + 1) + r, 1.0);
      aTrip.emplace_back(row, off_u_ + 2 * t + r, -1.0);
      lb_(row) = -robot_.acce_bound(r);
      ub_(row) = robot_.acce_bound(r);
      ++row;
    }
  }

  if (robot_.kinematics==Kinematics::DualAckermann) {
    // Predict acceleration slew over the WHOLE horizon. Limiting only the
    // first step lets the optimizer assume unrealistically abrupt braking at
    // subsequent steps, which becomes yaw overshoot with a finite-rate chassis.
    const double ratio=robot_.dt/(command_dt>0. ? command_dt : robot_.dt);
    for (int t=1;t<T_;++t) for (int r=0;r<2;++r) {
      aTrip.emplace_back(row,off_u_+2*t+r,1.);
      aTrip.emplace_back(row,off_u_+2*(t-1)+r,t==1 ? -(1.+ratio) : -2.);
      if (t>1) aTrip.emplace_back(row,off_u_+2*(t-2)+r,1.);
      const double jerk=r==0 ? robot_.dual.command_linear_jerk : robot_.dual.command_angular_jerk;
      const double delta=jerk*robot_.dt*robot_.dt;
      const double anchor=t==1 && applied_command ? -ratio*(*applied_command)(r) : 0.;
      lb_(row)=anchor-delta;ub_(row)=anchor+delta;
      if ((t==1 && !applied_command) || boundary_recovery[r]) {lb_(row)=-kInf;ub_(row)=kInf;}
      ++row;
    }
    const double curvature=robot_.dual.rollingCurvature();
    const double radius=robot_.dual.wheelOrbitRadius();
    // For a normal n of the steering cone or wheel-speed box, n.u <= b.
    // At the next actual tick h, even the most favourable allowed jerk gives
    // n.u_next >= n.(2*u - u_prev) - h^2 * |n|.j. A coarser MPC grid can
    // miss this necessary inequality and make the next QP infeasible.
    // Tighten the existing first-stage rows only. There is no obstacle or
    // distance parameter here and no post-solve modification of commands.
    auto nextTickBound=[&](double nv,double nw,double b) {
      if ((!p_.check_next_tick && !p_.check_jerk_horizon) || !applied_command || !applied_acceleration || dual_spin_ ||
          boundary_recovery[0] || boundary_recovery[1] ||
          !(command_dt>0. && command_dt<robot_.dt)) return b;
      const double prior=nv*applied_command->x()+nw*applied_command->y();
      const double j=std::abs(nv)*robot_.dual.command_linear_jerk+
                     std::abs(nw)*robot_.dual.command_angular_jerk;
      if (!p_.check_jerk_horizon)
        return std::min(b,.5*(b+prior+j*command_dt*command_dt));
      // At command tick k, even with maximal opposing jerk, the least
      // possible n.u_k is (k+1)n.u_0 - k*n.u_prev - k(k+1)h²|n|.j/2.
      // Reserve each of these necessary inequalities in the first QP
      // column, including the interval between consecutive MPC grid points.
      // After the minimum is reached the resulting upper bound increases.
      const double step=std::abs(nv)*jerkStep(robot_.dual.command_linear_jerk)+
                        std::abs(nw)*jerkStep(robot_.dual.command_angular_jerk);
      double tight=b;
      for (int k=1;k<=T_;++k) {
        const double bound=(b+k*prior)/(1.+k)+.5*k*step;
        if (bound>=tight) break;
        tight=bound;
      }
      return tight;
    };
    if (p_.check_jerk_horizon) {
      const int speed_row=3*(T_+1);
      for (int r=0;r<2;++r) {
        const double nv=(r==0), nw=(r==1);
        ub_(speed_row+r)=nextTickBound(nv,nw,ub_(speed_row+r));
        lb_(speed_row+r)=-nextTickBound(-nv,-nw,-lb_(speed_row+r));
      }
    }
    for (int t=0;t<T_;++t) {
      // Forward rolling: inner/outer steering cones, NOT an independent w box.
      for (int sign:{-1,1}) {
        aTrip.emplace_back(row,off_u_+2*t,-curvature);
        aTrip.emplace_back(row,off_u_+2*t+1,sign);
        lb_(row)=-kInf;
        ub_(row)=dual_spin_ ? kInf : (t==0 ? nextTickBound(-curvature,sign,0.) : 0.);
        ++row;
      }
      // Conservative wheel-speed bound v + radius*|w| <= wheel speed limit.
      for (int sign:{-1,1}) {
        aTrip.emplace_back(row,off_u_+2*t,1.);
        aTrip.emplace_back(row,off_u_+2*t+1,sign*radius);
        lb_(row)=-kInf;
        const double limit=robot_.dual.wheel_speed_limit;
        ub_(row)=t==0 ? nextTickBound(1.,sign*radius,limit) : limit;
        ++row;
      }
    }
  }

  // distance box: d_min <= d <= d_max
  for (int t = 0; t < T_; ++t) {
    aTrip.emplace_back(row, off_d_ + t, 1.0);
    lb_(row) = p_.d_min;
    ub_(row) = p_.d_max;
    ++row;
  }

  // avoidance: fa . s_xy(t+1) - d_t + e_{t,k} >= fb
#ifdef NEUPAN_STAGE_TIMING
  if (!timing::iterations.empty()) timing::iterations.back().first_obstacle_row=row;
#endif
  for (int t = 0; t < T_; ++t) {
    for (int k = 0; k < M_; ++k) {
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double az = robot_.kinematics==Kinematics::DualAckermann && !fa_list.empty() && fa_list[t].cols()==3 ? fa_list[t](k,2) : 0.;
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k)-fax*origin.x()-fay*origin.y()-az*origin.z();
      if (robot_.kinematics==Kinematics::DualAckermann) aTrip.emplace_back(row, 3 * (t + 1) + 2, az);
      aTrip.emplace_back(row, 3 * (t + 1) + 0, fax);
      aTrip.emplace_back(row, 3 * (t + 1) + 1, fay);
      aTrip.emplace_back(row, off_d_ + t, -1.0);
      aTrip.emplace_back(row, off_e_ + M_ * t + k, 1.0);
      lb_(row) = fa_list.empty() && robot_.kinematics==Kinematics::DualAckermann ? -kInf : fb;
      ub_(row) = kInf;
      ++row;
    }
  }

  // With a positive diagonal penalty, the minimizer over e >= deficit
  // is exactly max(0, deficit). No slack appears in any other cost or
  // constraint. The compact form retains every obstacle inequality.
  if (!p_.compact_qp) {
    for (int j = 0; j < M_ * T_; ++j) {
      aTrip.emplace_back(row, off_e_ + j, 1.0);
      lb_(row) = 0.0;
      ub_(row) = kInf;
      ++row;
    }
  }

  // a_t = (u_t - u_{t-1})/dt. Only the first interval follows the
  // control clock. Existing acceleration, jerk and wheel limits stay on u.
  for (int r=0;r<2;++r) {
    if (off_a_[r]<0) continue;
    for (int t=0;t<T_;++t) {
      const double h=t==0 && command_dt>0. ? command_dt : robot_.dt;
      const int idx=off_u_+2*t+r;
      aTrip.emplace_back(row,idx,1.);
      if (t) aTrip.emplace_back(row,idx-2,-1.);
      aTrip.emplace_back(row,off_a_[r]+t,-h);
      lb_(row)=ub_(row)=(!t && applied_command) ? (*applied_command)(r) : 0.;
      ++row;
    }
  }

  if (p_.check_jerk_horizon && robot_.kinematics==Kinematics::DualAckermann) {
    // A simultaneous drop in speed and yaw rate can force the next two
    // ticks onto opposite sides of the steering cone. For either sign of
    // yaw rate, |w0| <= 2*K*v1 + K*v2 + j_w*h². Substituting the greatest
    // attainable v1 and v2 gives a joint bound on the first command.
    // This covers the corner missed by extrapolating each face separately.
    const double K=robot_.dual.rollingCurvature();
    const bool active=applied_command && applied_acceleration && !dual_spin_ &&
        !boundary_recovery[0] && !boundary_recovery[1] && command_dt>0. && command_dt<robot_.dt;
    // At the next command tick each axis obeys both acceleration
    // and jerk. The mixed faces are also necessary: one wheel channel
    // may be acceleration-limited while the other is jerk-limited.
    // For n.u <= b the lower support for axis i is
    // max(n_i*u_i - |n_i|*A_i*h, n_i*(2*u_i-last_i) - |n_i|*j_i*h^2).
    // The two same-type faces are already enforced above.
    const Vec2 da=robot_.acce_bound*(command_dt/robot_.dt);
    const Vec2 dj(jerkStep(robot_.dual.command_linear_jerk),jerkStep(robot_.dual.command_angular_jerk));
    const Vec2 last=applied_command ? *applied_command : Vec2::Zero();
    auto mixed=[&](Vec2 n,double limit) {
      for (int k=0;k<2;++k) {
        const int j=1-k;
        aTrip.emplace_back(row,off_u_+k,2.*n[k]);
        aTrip.emplace_back(row,off_u_+j,n[j]);
        lb_(row)=-kInf;
        ub_(row)=active ? limit+n[k]*last[k]+std::abs(n[k])*dj[k]+std::abs(n[j])*da[j] : kInf;
        ++row;
      }
    };
    for (int sign:{-1,1}) {
      mixed(Vec2(-K,sign),0.);
      mixed(Vec2(1.,sign*robot_.dual.wheelOrbitRadius()),robot_.dual.wheel_speed_limit);
    }
    const double J=5.*jerkStep(robot_.dual.command_linear_jerk)+
        jerkStep(robot_.dual.command_angular_jerk)/K;
    for (int sign:{-1,1}) {
      aTrip.emplace_back(row,off_u_,-1.);
      aTrip.emplace_back(row,off_u_+1,sign/(7.*K));
      lb_(row)=-kInf;
      ub_(row)=active ? (J-4.*applied_command->x())/7. : kInf;
      ++row;
    }
  }
  if (steeringSlew()>0.) {
    // Steering changes can force an align-and-relaunch even at modest
    // angular acceleration. For positive v, the reachable inner-wheel
    // interval maps exactly to k_lo*v <= w <= k_hi*v. Penalize excess
    // without making the collision or jerk constraints infeasible.
    const Vec2 band=steeringBand(applied_command,command_dt);
    for (int side:{-1,1}) {
      aTrip.emplace_back(row,off_u_,-side*band[side>0]);
      aTrip.emplace_back(row,off_u_+1,side);
      aTrip.emplace_back(row,nz_-1,-1.);
      lb_(row)=-kInf;ub_(row)=0.;
      ++row;
    }
    // A linear exact penalty supplements the quadratic at very small
    // velocities. It requires an explicit nonnegative epigraph variable.
    if (p_.turn_slew_linear>0.) {
      aTrip.emplace_back(row,nz_-1,1.);
      lb_(row)=0.;ub_(row)=kInf;
      ++row;
    }
  }
  if (row != nc_) throw std::logic_error("nrmp: constraint row mismatch");

  A_.setZero();
  A_.setFromTriplets(aTrip.begin(), aTrip.end());
}

NRMP::Result NRMP::solve(const Mat3X& nom_s, const Mat2X& nom_u,
                         const Mat3X& ref_s, const Vec& ref_us,
                         const std::vector<Mat>& fa_list,
                         const std::vector<Vec>& fb_list,
                         const Vec2* applied_command, double command_dt,
                         const Vec2* applied_acceleration,const WheelFeedback* feedback,const Density* density) {
  assemble(nom_s, nom_u, ref_s, ref_us, fa_list, fb_list,
           applied_command, command_dt, applied_acceleration,feedback,density);

  if (!initialized_) {
    solver_ = std::make_unique<OsqpEigen::Solver>();
    solver_->settings()->setVerbosity(std::getenv("NEUPAN_OSQP_VERBOSE") != nullptr);
    solver_->settings()->setWarmStart(true);
    solver_->settings()->setPolish(true);
    solver_->settings()->setAbsoluteTolerance(p_.solver_eps);
    solver_->settings()->setRelativeTolerance(p_.solver_eps);
    if (p_.adaptive_rho_ratio>0.)
      solver_->settings()->setAdaptiveRhoTolerance(p_.adaptive_rho_ratio);
    solver_->settings()->setMaxIteration(p_.solver_max_iter);
    solver_->data()->setNumberOfVariables(nz_);
    solver_->data()->setNumberOfConstraints(nc_);
    if (!solver_->data()->setHessianMatrix(P_) ||
        !solver_->data()->setGradient(q_) ||
        !solver_->data()->setLinearConstraintsMatrix(A_) ||
        !solver_->data()->setLowerBound(lb_) ||
        !solver_->data()->setUpperBound(ub_) || !solver_->initSolver())
      throw std::runtime_error("nrmp: OSQP init failed");
    initialized_ = true;
  } else {
    // Both matrices keep a fixed upper-triangular/CSC pattern. Update
    // P together with q when stationary terminal samples enter the horizon.
    if (osqp_update_data_mat(solver_->solver().get(),
                             P_.valuePtr(), nullptr, P_.nonZeros(),
                             A_.valuePtr(), nullptr, A_.nonZeros()) != 0 ||
        !solver_->updateGradient(q_) || !solver_->updateBounds(lb_, ub_))
      throw std::runtime_error("nrmp: OSQP update failed");
  }

  Result res;
#ifdef NEUPAN_STAGE_TIMING
  const auto solve_start = timing::Clock::now();
#endif
  const bool no_error =
      solver_->solveProblem() == OsqpEigen::ErrorExitFlag::NoError;
#ifdef NEUPAN_STAGE_TIMING
  if (!timing::iterations.empty()) timing::iterations.back().osqp = timing::elapsed(solve_start);
#endif
  res.status = static_cast<int>(solver_->getStatus());
  res.success = no_error && solver_->getStatus() == OsqpEigen::Status::Solved;

#ifdef NEUPAN_STAGE_TIMING
  static const bool opt_trace=std::getenv("NEUPAN_OPT_TRACE")!=nullptr;
  if (opt_trace && robot_.kinematics==Kinematics::DualAckermann) {
    const auto& info=*solver_->solver().get()->info;
    const int speed=3*(T_+1),first=speed+2*T_,cone=first+2*T_+2*(T_-1);
    std::fprintf(stderr,"OPT,%lu,%zu,%d,%d,%d,%.8g,%.8g,%.8g,%.8g,%d",
        timing::frame,timing::iterations.size(),res.status,int(info.iter),int(info.rho_updates),
        info.prim_res,info.dual_res,info.rho_estimate,info.duality_gap,int(jerk_boundary_recovery_));
    for (int j: {speed,speed+1,first,first+1,cone,cone+1,nc_-2,nc_-1})
      std::fprintf(stderr,",%.10g,%.10g",lb_(j),ub_(j));
    std::fputc('\n',stderr);
  }
#endif
  const Vec z = solver_->getSolution();
  res.s = Eigen::Map<const Mat>(z.data(), 3, T_ + 1);
  if (p_.relative_state_qp) res.s.colwise()+=nom_s.col(0);
  res.u = Eigen::Map<const Mat>(z.data() + off_u_, 2, T_);
  res.d = z.segment(off_d_, T_);
  res.objective =
      objective(res.s, res.u, res.d, nom_s, ref_s, ref_us, fa_list, fb_list, applied_command, command_dt, applied_acceleration,density);
#ifdef NEUPAN_STAGE_TIMING
  // For a solved, low-speed request retain the velocity box multiplier
  // and the component of the obstacle-row Lagrangian gradient along the
  // current heading. A projection is a diagnostic, not a physical force.
  if (res.success && robot_.kinematics==Kinematics::DualAckermann && !dual_spin_ &&
      !timing::iterations.empty() && std::abs(res.u(0,0))<.01) {
    auto& counters=timing::iterations.back();
    const auto& y=solver_->getDualSolution();
    counters.slow=true;
    counters.requested_speed=ref_us(0);
    counters.speed_dual=y(counters.first_speed_row);
    if (!fa_list.empty() && M_>0) {
      const Vec2 f(std::cos(nom_s(2,0)),std::sin(nom_s(2,0)));
      for(int t=0;t<T_;++t)
        counters.along_obstacles+=f.dot(fa_list[t].leftCols(2).transpose()*
                                           y.segment(counters.first_obstacle_row+t*M_,M_));
    }
  }
  // Opt-in, offline only. One row per prediction step, with separate PAN
  // iterates and signed OSQP duals. Never use traced runs for time budgets.
  static const bool trace = std::getenv("NEUPAN_QP_TRACE") != nullptr;
  if ((trace || opt_trace) && robot_.kinematics == Kinematics::DualAckermann && res.success) {
    const auto& y = solver_->getDualSolution();
    const auto dock=p_.dock(robot_,nom_s.col(0),ref_s,ref_us);
    const int speed = 3*(T_+1), first = speed+2*T_, jerk = first+2*T_;
    const int cone = jerk+2*(T_-1), distance = cone+4*T_, obs = distance+T_;
    for (int t=0; t<T_; ++t) {
      const Vec3 error = res.s.col(t+1)-ref_s.col(t+1);
      Vec2 prev = Vec2::Zero();
      if (t) prev = res.u.col(t-1);
      else if (applied_command) prev = *applied_command;
      const double shift = .5*(p_.control_change_weight.array()*
                               (res.u.col(t)-prev).array().square()).sum();
      Vec3 metric=p_.stateMetric();
      if (robot_.kinematics==Kinematics::DualAckermann) metric.z()=p_.headingNorm(ref_us(t));
      const double pos = (metric.array()*error.array()).square().sum()+
          (ref_us(t)==0. ? dock.loss(res.s(2,t+1))+dock.reachLoss(res.s.col(t+1),ref_s.col(t+1).head<2>()):0.)+
          ((t+1==T_ ? p_.end_cost : 0.)+(ref_us(t)==0. ? dock.position : 0.))*error.head<2>().squaredNorm();
      const double correction=(metric.x()*metric.x()+(t+1==T_?p_.end_cost:0.)+
          (ref_us(t)==0.?dock.position:0.))*(p_.positionLoss(error.head<2>().squaredNorm())-error.head<2>().squaredNorm());
      const double vel = std::pow(p_.p_u*(res.u(0,t)-ref_us(t)),2)+p_.stoppingLoss(robot_,ref_us,t,res.u.col(t))+
          p_.capture(robot_,ref_us,ref_s,nom_s.col(0),t,res.u(0,t)).loss;
      const double slack = .5*p_.ro_obs*z.segment(off_e_+M_*t,M_).squaredNorm();
      double closest=1.e3;
      if (!fa_list.empty() && M_>0)
        closest=(fa_list[t]*res.s.col(t+1).head(fa_list[t].cols())-fb_list[t]).minCoeff();
      Vec2 force=Vec2::Zero();
      if (!fa_list.empty())
        force=fa_list[t].leftCols(2).transpose()*y.segment(obs+t*M_,M_);
      std::fprintf(stderr,"QP,%lu,%zu,%d",timing::frame,timing::iterations.size(),t);
      for (double x : {ref_us(t),res.u(0,t),res.u(1,t),res.d(t),closest,
                       ref_s(0,t+1),ref_s(1,t+1),ref_s(2,t+1),
                       res.s(0,t+1),res.s(1,t+1),res.s(2,t+1),
                       pos+correction,vel,shift,slack,-p_.eta*res.d(t),y(speed+2*t),
                       y(first+2*t),y(first+2*t+1),t ? y(jerk+2*(t-1)) : 0.,
                       t ? y(jerk+2*(t-1)+1) : 0.,y(cone+4*t),y(cone+4*t+1),
                       y(distance+t),force.x(),force.y(),
                       lb_(first+2*t),ub_(first+2*t),res.objective})
        std::fprintf(stderr,",%.8g",x);
      std::fputc('\n',stderr);
    }
  }
#endif
  return res;
}

double NRMP::objective(const Mat3X& s, const Mat2X& u, const Vec& d,
                       const Mat3X& nom_s, const Mat3X& ref_s,
                       const Vec& ref_us, const std::vector<Mat>& fa_list,
                       const std::vector<Vec>& fb_list,
                       const Vec2* applied_command, double command_dt,
                       const Vec2* applied_acceleration,const Density* density) const {
  const auto dock=p_.dock(robot_,nom_s.col(0),ref_s,ref_us);
  double J = p_.end_cost*(s.col(T_)-ref_s.col(T_)).head<2>().squaredNorm();
  J+=.5*drive_penalty_*u(0,0)*u(0,0);
  if(p_.coast_cost>0.) for(int t=1;t<=T_;++t) if(ref_us(t-1)==0.)
    J+=p_.coast_cost*p_.positionLoss((p_.coastPoint(s,t,robot_.dt)-ref_s.col(t).head<2>()).squaredNorm());
  if (p_.tracking_scale>0.) for (int t=0;t<=T_;++t) {
    const double r2=(s.col(t)-ref_s.col(t)).head<2>().squaredNorm();
    const double w=p_.stateMetric().x()*p_.stateMetric().x()+(t==T_?p_.end_cost:0.)+
        (t && ref_us(t-1)==0.?dock.position:0.);
    J+=w*(p_.positionLoss(r2)-r2);
  }
  if (density && p_.hasOccupancyCost())
    for (int k=0;k<T_;++k)
      J+=density->at(k).poseValue(s.col(k+1)-nom_s.col(k+1));
  if (density && p_.hasContinuation())
    J+=density->at(T_).value(p_.extrapolate(s,T_,robot_.dt)-p_.extrapolate(nom_s,T_,robot_.dt));
  for (int t=0;t<T_;++t) if (ref_us(t)==0.)
    J+=dock.position*(s.col(t+1)-ref_s.col(t+1)).head<2>().squaredNorm()+dock.loss(s(2,t+1))+
       dock.reachLoss(s.col(t+1),ref_s.col(t+1).head<2>());
  if(robot_.kinematics==Kinematics::DualAckermann && p_.steering_step>0.)
    J+=p_.steeringCost(u.col(0),robot_.dual,steering_.angles);
  if(robot_.kinematics==Kinematics::DualAckermann && p_.wheel_change>0.) {
    Vec2 left=applied_command ? *applied_command : Vec2::Zero();
    for (int k=0;k<T_;++k) {
      J+=p_.wheelCost(u.col(k),left,robot_.dual,(!k && command_dt>0.) ? command_dt:robot_.dt);
      left=u.col(k);
    }
  }
  if (p_.acceleration_change_weight.maxCoeff()>0.) {
    Vec2 prev=applied_command ? *applied_command : Vec2::Zero();
    Vec2 a=applied_acceleration ? *applied_acceleration : Vec2::Zero();
    for (int t=0;t<T_;++t) {
      const double dt=t==0 && command_dt>0. ? command_dt : robot_.dt;
      const Vec2 next=(u.col(t)-prev)/dt;
      J+=.5*(p_.acceleration_change_weight.array()*(next-a).array().square()).sum();
      a=next;
      prev=u.col(t);
    }
  }
  for (int t = 0; t <= T_; ++t)
    for (int r = 0; r < 3; ++r) {
      if (r == 2 && robot_.kinematics == Kinematics::Omni) continue;
      const double weight=(r==2 && robot_.kinematics==Kinematics::DualAckermann) ?
          p_.headingNorm(ref_us(std::max(0,t-1))) : p_.stateMetric()(r);
      const double diff = weight * s(r, t) - weight * ref_s(r, t);
      J += diff * diff;
    }
  for (int t = 0; t < T_; ++t) {
    const double diff = p_.p_u * u(0, t) - p_.p_u * ref_us(t);
    J+=p_.stoppingLoss(robot_,ref_us,t,u.col(t));
    if(p_.speed_spread_cost>0.) J+=p_.spreadLoss(t,ref_us,u);
    J+=p_.capture(robot_,ref_us,ref_s,nom_s.col(0),t,u(0,t)).loss;
    J+=p_.pathLoss(ref_s,t+1,s.col(t+1).head<2>()).loss;
    if(center_.cols()) J+=p_.proximalLoss(u.col(t)-center_.col(t));
    J += diff * diff;
    if (robot_.kinematics == Kinematics::DualAckermann)
      J += .5 * p_.yaw_rate_weight * u(1, t) * u(1, t);
    if (t > 0) {
      J += 0.5*(p_.control_change_weight.array()*(u.col(t)-u.col(t-1)).array().square()).sum();
    } else if (applied_command) {
      J += 0.5*(p_.control_change_weight.array()*(u.col(0)-*applied_command).array().square()).sum();
    } else {
      J += 0.5*(p_.control_change_weight.array()*u.col(0).array().square()).sum();
    }
  }
  J += 0.5 * p_.bk * (s - nom_s).squaredNorm();
  J -= p_.eta * d.sum();
  for (int t = 0; t < T_; ++t)
    for (int k = 0; k < M_; ++k) {
      if (fa_list.empty() && robot_.kinematics==Kinematics::DualAckermann) continue;
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k);
      const double az = robot_.kinematics==Kinematics::DualAckermann && !fa_list.empty() && fa_list[t].cols()==3 ? fa_list[t](k,2) : 0.;
      const double I = fax * s(0,t+1) + fay * s(1,t+1) + az*s(2,t+1) - fb - d(t);
      const double neg = std::max(-I, 0.0);
      J += 0.5 * p_.ro_obs * neg * neg;
    }
  if (steeringSlew()>0.) {
    const Vec2 band=steeringBand(applied_command,command_dt);
    const double excess=std::max({0.,band.x()*u(0,0)-u(1,0),u(1,0)-band.y()*u(0,0)});
    J+=.5*steeringSlew()*excess*excess+p_.turn_slew_linear*excess;
  }
  return J;
}

}  // namespace neupan
