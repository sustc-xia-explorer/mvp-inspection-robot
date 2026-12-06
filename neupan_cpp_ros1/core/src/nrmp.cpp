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

#include <cstdlib>
#include <stdexcept>

namespace neupan {

namespace {
// real inf in the bounds makes the v1.0 duality-gap
// termination check produce NaN and the solver never reports Solved.
constexpr double kInf = OSQP_INFTY;
}

NRMP::NRMP(const Robot& robot, const NRMPParams& params)
    : robot_(robot), p_(params), T_(robot.T), M_(params.max_num) {
  off_u_ = 3 * (T_ + 1);
  off_d_ = off_u_ + 2 * T_;
  off_e_ = off_d_ + T_;
  nz_ = off_e_ + M_ * T_;

  // rows: init eq (3) | dynamics (3T) | speed (2T) | first step (2) | acce (2(T-1)) |
  //       d box (T) | avoidance (M*T) | e >= 0 (M*T)
  nc_ = 3 + 3 * T_ + 2 * T_ + 2 * T_ + T_ + 2 * M_ * T_;
  if (robot_.kinematics==Kinematics::DualAckermann) nc_+=4*T_+2*(T_-1);

  P_.resize(nz_, nz_);
  A_.resize(nc_, nz_);
  q_.resize(nz_);
  lb_.resize(nc_);
  ub_.resize(nc_);
}

NRMP::~NRMP() = default;
NRMP::NRMP(NRMP&&) = default;
NRMP& NRMP::operator=(NRMP&&) = default;

void NRMP::buildFaFb(const std::vector<Mat>& mu_list,
                     const std::vector<Mat2X>& lam_list,
                     const std::vector<Mat2X>& point_list,
                     std::vector<Mat>& fa_list, std::vector<Vec>& fb_list) const {
  fa_list.assign(T_, Mat::Zero(M_, 2));
  fb_list.assign(T_, Vec::Zero(M_));

  if (mu_list.empty() && robot_.kinematics==Kinematics::DualAckermann && robot_.dual.curvature_reference) {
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
                    const Vec2* applied_acceleration) {
  jerk_boundary_recovery_=false;
  Vec3 qs = p_.q_s;
  // Python Robot.C0_cost for omni tracks position only, not body yaw.
  if (robot_.kinematics == Kinematics::Omni) qs(2) = 0.0;

  // ---- Hessian P (diagonal) and gradient q ----
  // cvxpy objective J(z) = z' Q z + c' z; OSQP form 0.5 z' P z + q' z with
  // P = 2 Q. Terms: ||q_s .* s - q_s .* ref_s||^2, ||p_u u_v - p_u ref_us||^2,
  // 0.5 bk ||s - nom_s||^2, -eta sum(d), 0.5 ro_obs ||e||^2.
  std::vector<Eigen::Triplet<double>> pTrip;
  pTrip.reserve(nz_);
  q_.setZero();

  for (int t = 0; t <= T_; ++t) {
    for (int r = 0; r < 3; ++r) {
      const int j = 3 * t + r;
      pTrip.emplace_back(j, j, 2.0 * qs(r) * qs(r) + p_.bk);
      const double gamma_a = qs(r) * ref_s(r, t);
      q_(j) = -2.0 * qs(r) * gamma_a - p_.bk * nom_s(r, t);
    }
  }
  for (int t = 0; t < T_; ++t) {
    const int jv = off_u_ + 2 * t;
    pTrip.emplace_back(jv, jv, 2.0 * p_.p_u * p_.p_u);
    pTrip.emplace_back(jv + 1, jv + 1, 0.0);
    q_(jv) = -2.0 * p_.p_u * (p_.p_u * ref_us(t));
  }
  for (int t = 0; t < T_; ++t) {
    const int jd = off_d_ + t;
    pTrip.emplace_back(jd, jd, 0.0);
    q_(jd) = -p_.eta;
  }
  for (int j = off_e_; j < nz_; ++j) pTrip.emplace_back(j, j, p_.ro_obs);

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

  P_.setZero();
  P_.setFromTriplets(pTrip.begin(), pTrip.end());

  // ---- Constraints ----
  std::vector<Eigen::Triplet<double>> aTrip;
  aTrip.reserve(20 * T_ + 6 * M_ * T_);
  int row = 0;

  // init: s_0 == nom_s[:, 0]
  for (int r = 0; r < 3; ++r) {
    aTrip.emplace_back(row, r, 1.0);
    lb_(row) = ub_(row) = nom_s(r, 0);
    ++row;
  }

  // dynamics: A_t s_t + B_t u_t - s_{t+1} == -C_t
  for (int t = 0; t < T_; ++t) {
    Mat33 A;
    Mat32 B;
    Vec3 C;
    robot_.linearize(nom_s.col(t), nom_u.col(t), A, B, C);

    for (int r = 0; r < 3; ++r) {
      // Keep a fixed sparsity pattern: insert all entries that can ever be
      // nonzero for either model, even when currently zero.
      aTrip.emplace_back(row, 3 * t + r, A(r, r));
      if (r < 2) aTrip.emplace_back(row, 3 * t + 2, A(r, 2));
      aTrip.emplace_back(row, off_u_ + 2 * t, B(r, 0));
      aTrip.emplace_back(row, off_u_ + 2 * t + 1, B(r, 1));
      aTrip.emplace_back(row, 3 * (t + 1) + r, -1.0);
      lb_(row) = ub_(row) = -C(r);
      ++row;
    }
  }

  // speed box: |u| <= max_speed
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
    for (int t=0;t<T_;++t) {
      // Forward rolling: inner/outer steering cones, NOT an independent w box.
      for (int sign:{-1,1}) {
        aTrip.emplace_back(row,off_u_+2*t,-curvature);
        aTrip.emplace_back(row,off_u_+2*t+1,sign);
        lb_(row)=-kInf;ub_(row)=dual_spin_ ? kInf : 0.;++row;
      }
      // Conservative wheel-speed bound v + radius*|w| <= wheel speed limit.
      for (int sign:{-1,1}) {
        aTrip.emplace_back(row,off_u_+2*t,1.);
        aTrip.emplace_back(row,off_u_+2*t+1,sign*radius);
        lb_(row)=-kInf;ub_(row)=robot_.dual.wheel_speed_limit;++row;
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
  for (int t = 0; t < T_; ++t) {
    for (int k = 0; k < M_; ++k) {
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k);
      aTrip.emplace_back(row, 3 * (t + 1) + 0, fax);
      aTrip.emplace_back(row, 3 * (t + 1) + 1, fay);
      aTrip.emplace_back(row, off_d_ + t, -1.0);
      aTrip.emplace_back(row, off_e_ + M_ * t + k, 1.0);
      lb_(row) = fa_list.empty() && robot_.kinematics==Kinematics::DualAckermann &&
                 robot_.dual.curvature_reference ? -kInf : fb;
      ub_(row) = kInf;
      ++row;
    }
  }

  // e >= 0
  for (int j = 0; j < M_ * T_; ++j) {
    aTrip.emplace_back(row, off_e_ + j, 1.0);
    lb_(row) = 0.0;
    ub_(row) = kInf;
    ++row;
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
                         const Vec2* applied_acceleration) {
  assemble(nom_s, nom_u, ref_s, ref_us, fa_list, fb_list,
           applied_command, command_dt, applied_acceleration);

  if (!initialized_) {
    solver_ = std::make_unique<OsqpEigen::Solver>();
    solver_->settings()->setVerbosity(std::getenv("NEUPAN_OSQP_VERBOSE") != nullptr);
    solver_->settings()->setWarmStart(true);
    solver_->settings()->setPolish(true);
    solver_->settings()->setAbsoluteTolerance(1e-5);
    solver_->settings()->setRelativeTolerance(1e-5);
    solver_->settings()->setMaxIteration(10000);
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
    if (osqp_update_data_mat(solver_->solver().get(), nullptr, nullptr, 0,
                             A_.valuePtr(), nullptr, A_.nonZeros()) != 0 ||
        !solver_->updateGradient(q_) || !solver_->updateBounds(lb_, ub_))
      throw std::runtime_error("nrmp: OSQP update failed");
  }

  Result res;
  const bool no_error =
      solver_->solveProblem() == OsqpEigen::ErrorExitFlag::NoError;
  res.status = static_cast<int>(solver_->getStatus());
  res.success = no_error && solver_->getStatus() == OsqpEigen::Status::Solved;

  const Vec z = solver_->getSolution();
  res.s = Eigen::Map<const Mat>(z.data(), 3, T_ + 1);
  res.u = Eigen::Map<const Mat>(z.data() + off_u_, 2, T_);
  res.d = z.segment(off_d_, T_);
  res.objective =
      objective(res.s, res.u, res.d, nom_s, ref_s, ref_us, fa_list, fb_list, applied_command);
  return res;
}

double NRMP::objective(const Mat3X& s, const Mat2X& u, const Vec& d,
                       const Mat3X& nom_s, const Mat3X& ref_s,
                       const Vec& ref_us, const std::vector<Mat>& fa_list,
                       const std::vector<Vec>& fb_list,
                       const Vec2* applied_command) const {
  double J = 0.0;
  for (int t = 0; t <= T_; ++t)
    for (int r = 0; r < 3; ++r) {
      if (r == 2 && robot_.kinematics == Kinematics::Omni) continue;
      const double diff = p_.q_s(r) * s(r, t) - p_.q_s(r) * ref_s(r, t);
      J += diff * diff;
    }
  for (int t = 0; t < T_; ++t) {
    const double diff = p_.p_u * u(0, t) - p_.p_u * ref_us(t);
    J += diff * diff;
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
      if (fa_list.empty() && robot_.kinematics==Kinematics::DualAckermann && robot_.dual.curvature_reference) continue;
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k);
      const double I = fax * s(0, t + 1) + fay * s(1, t + 1) - fb - d(t);
      const double neg = std::max(-I, 0.0);
      J += 0.5 * p_.ro_obs * neg * neg;
    }
  return J;
}

}  // namespace neupan
