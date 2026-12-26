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

#include <optional>
#include <string>
#include <vector>

#include "neupan/dune.hpp"
#include "neupan/dynamic_prediction.hpp"
#include "neupan/nrmp.hpp"
#include "neupan/robot.hpp"
#include "neupan/types.hpp"

namespace neupan {

// Port of neupan/blocks/pan.py: the proximal alternating-minimization
// outer loop coupling DUNE and NRMP.
class PAN {
 public:
  struct Options {
    int iter_num = 2;
    int dune_max_num = 100;
    double iter_threshold = 0.1;
    // Optional motion hypotheses in seconds, and SQP initialization in radians.
    bool compensate_scan_age=false;
    double flow_time_band=0., seed_heading=0.;
    bool extended_search=false;
    bool absolute_basis=false;
    bool curvature_basis=false;
    bool sample_clock=false;
    bool sample_slew=false;
    bool nonlinear_rollout=false;
    int refine_rounds=0;
    // Part of the speed error already represented by the initial fit
    // uncertainty, in m/s. Add only independent variance beyond that
    // resolution. The baseline and raw scan are unmodified.
    double registration_floor=0.;
    double registrationNoise(double rate) const {
      const double x=registration_sigma*rate;
      if(!(registration_floor>0.))return x;
      return std::sqrt(std::max(0.,x*x-registration_floor*registration_floor));
    }
    double registration_sigma=0.; // fractional body-speed error at a new surface
    double initial_sigma=0.; // speed ambiguity of a single arc observation
    double radius_scale=0.;      // length for saturation of fit uncertainty
    double radius_sigma=0.;      // relative fit uncertainty
    double velocity_sigma=0.;    // past velocity innovation scale
    double flow_sigma=0., track_sigma=0.;  // uncertainty per projected metre and per moving track
    bool flush_denormals = false;
  };

  PAN(const Robot& robot, const std::string& dune_checkpoint,
      const NRMPParams& nrmp_params, const Options& opts);

  struct Output {
    Mat3X opt_s;
    Mat2X opt_u;
    Vec opt_d;
    double min_distance;  // min DUNE distance at stage 0 (inf if no points)
    Vec measured_distances; // Input order. Unsampled entries are infinity.
    Mat2X dune_points;    // downsampled obstacle points fed to DUNE (stage 0)
    Mat2X nrmp_points;    // closest points used by NRMP (visualization)
    // False: no solve converged, so opt_u is the nominal with no avoidance.
    bool solved = false;
    double seed_heading=0.;
    int solver_status = -1;  // raw OsqpEigen::Status of the last solve
  };

  // points: (2, N) global frame, may be empty (0 cols).
  Output forward(Mat3X nom_s, Mat2X nom_u, const Mat3X& ref_s,
                 const Vec& ref_us, const Mat2X& points,
                 const Vec2* applied_command = nullptr, double command_dt = 0.0,
                 const Vec2* applied_acceleration = nullptr,
                 const Mat2X* point_velocities = nullptr, double scan_age=0.,
                 const Mat2X* speed_growth = nullptr,
                 const std::vector<DynamicPrediction::OccludedArc>* occluded = nullptr,
                 const std::vector<DynamicPrediction::Surface>* surfaces = nullptr,
                 const WheelFeedback* feedback = nullptr);

  void reset() { prev_.reset(); }
  NRMP& nrmp() { return nrmp_; }
 private:
  struct PointFlow {
    std::vector<Mat2X> point_flow, obs_points;
    std::vector<Mat22> R;
  };
  PointFlow generatePointFlow(const Mat3X& nom_s, const Mat2X& points,
                             const Mat2X* point_velocities, double scan_age,
                             const Mat2X* speed_growth,
                             const std::vector<DynamicPrediction::OccludedArc>* occluded) const;
  bool stopCriteria(const Mat3X& nom_s, const Mat2X& nom_u,
                    const DUNE::Output* dune_out);

  Robot robot_;
  DUNE dune_;
  NRMP nrmp_;
  Options opts_;

  // previous iteration values for the stop criterion (persists across
  // frames, as upstream)
  struct Prev {
    Mat3X nom_s;
    Mat2X nom_u;
    std::vector<Mat> mu_list;
    std::vector<Mat2X> lam_list;
  };
  std::optional<Prev> prev_;
};

}  // namespace neupan
