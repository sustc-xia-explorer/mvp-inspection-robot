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

#include <OsqpEigen/OsqpEigen.h>

#include <memory>
#include <vector>

#include "neupan/robot.hpp"
#include "neupan/types.hpp"

namespace neupan {

// Adjustable weights, mirroring the NRMP / adjust kwargs in nrmp.py.
struct NRMPParams {
  int max_num = 10;     // nrmp_max_num
  Vec3 q_s = Vec3::Ones();  // scalar q_s == all three entries equal
  double p_u = 1.0;
  double eta = 10.0;
  double d_max = 1.0;
  double d_min = 0.1;
  double ro_obs = 400.0;
  double bk = 0.1;
  Vec2 control_change_weight = Vec2::Zero();  // 0 keeps the original Python objective
  Vec2 acceleration_change_weight = Vec2::Zero();  // soft jerk cost per change in acceleration
  double yaw_rate_weight = 0.;  // quadratic angular rate cost for dual Ackermann
  // Soft forward arc-length budget per occupied prediction stage.
  // Zero preserves the original decision vector and sparse matrix pattern.
  double encounter_weight = 0.;
  bool check_jerk_horizon = false;  // reserve all control ticks until acceleration can unwind
  bool check_next_tick = false;  // command period shorter than the prediction grid
  bool compact_qp = false;       // omit redundant slack lower bounds
  bool relative_state_qp = false; // optimize pose increments about the measured pose
  // Residual imbalance needed to refactor the ADMM system. Does not
  // modify the absolute or relative termination tolerances. Zero uses OSQP defaults.
  double adaptive_rho_ratio = 0.;
  double solver_eps = 1e-5;      // OSQP absolute and relative residual tolerances
};

// Port of neupan/blocks/nrmp.py with the cvxpy problem restated as a QP for
// OSQP. The neg()-penalty cost 0.5*ro_obs*||neg(I)||^2 is reformulated with
// slack variables e >= max(0, -I), which is exact at the optimum.
//
// Base variables are [ s (3*(T+1)) | u (2*T) | d (T) | e (max_num*T) ].
// Optional blocks append T encounter slacks and T accelerations per
// penalized control axis. An unmodified profile adds no extra variables.
class NRMP {
 public:
  NRMP(const Robot& robot, const NRMPParams& params);
  ~NRMP();

  // The user-declared destructor suppresses the implicit move members; bring
  // them back so NRMP (and PAN/NeuPANPlanner above it) stay movable. Defined
  // in the .cpp where OsqpEigen::Solver is a complete type.
  NRMP(NRMP&&);
  NRMP& operator=(NRMP&&);

  struct Result {
    Mat3X s;           // (3, T+1)
    Mat2X u;           // (2, T)
    Vec d;             // (T,)
    double objective;  // recomputed in the original cvxpy form
    bool success = false;
    int status = -1;  // raw OsqpEigen::Status value, for diagnostics
  };

  // fa_list: T of (max_num, 2); fb_list: T of (max_num,). Pass empty lists
  // for the no-point case (equivalent to zero fa/fb upstream).
  Result solve(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
               const Vec& ref_us, const std::vector<Mat>& fa_list,
               const std::vector<Vec>& fb_list,
               const Vec2* applied_command = nullptr, double command_dt = 0.0,
               const Vec2* applied_acceleration = nullptr);

  // Port of generate_coefficient_parameter_value: build fa/fb for stages
  // 1..T from the DUNE outputs (mu/lam/points are distance-sorted, the
  // first max_num points are kept, short stages padded with point 0).
  void buildFaFb(const std::vector<Mat>& mu_list,
                 const std::vector<Mat2X>& lam_list,
                 const std::vector<Mat2X>& point_list,
                 std::vector<Mat>& fa_list, std::vector<Vec>& fb_list) const;

  // Changing params alters the Hessian; force a solver re-init on next solve.
  void updateParams(const NRMPParams& params);
  const NRMPParams& params() const { return p_; }
  // At stage k set a travel budget limits[k] - along.dot(initial_position).
  // Forward speeds are nonnegative. A turn consumes the same arc length.
  // A limit of +infinity leaves the corresponding stage unconstrained.
  void setEncounter(const Vec2& along, const std::vector<double>& limits);
  void clearEncounter() { limits_.clear(); }
  bool hasEncounter() const { return !limits_.empty(); }
  void setDualSpin(bool spin) { dual_spin_ = spin; }
  bool jerkBoundaryRecovery() const { return jerk_boundary_recovery_; }

  // Objective in the original cvxpy form, evaluated at a given solution.
  double objective(const Mat3X& s, const Mat2X& u, const Vec& d,
                   const Mat3X& nom_s, const Mat3X& ref_s, const Vec& ref_us,
                   const std::vector<Mat>& fa_list,
                   const std::vector<Vec>& fb_list,
                   const Vec2* applied_command = nullptr, double command_dt = 0.,
                   const Vec2* applied_acceleration = nullptr) const;

 private:
  void assemble(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
                const Vec& ref_us, const std::vector<Mat>& fa_list,
                const std::vector<Vec>& fb_list,
                const Vec2* applied_command, double command_dt,
                const Vec2* applied_acceleration);

  Vec2 along_ = Vec2::Zero();
  std::vector<double> limits_;
  Robot robot_;
  NRMPParams p_;
  int T_, M_, nz_, nc_;
  int off_u_, off_d_, off_e_;
  int off_a_[2]={-1,-1};

  Eigen::SparseMatrix<double> P_, A_;
  Vec q_, lb_, ub_;

  std::unique_ptr<OsqpEigen::Solver> solver_;
  bool initialized_ = false;
  bool dual_spin_ = false;
  bool jerk_boundary_recovery_ = false;
};

}  // namespace neupan
