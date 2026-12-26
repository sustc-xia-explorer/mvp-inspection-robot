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

#include "neupan/pan.hpp"
#include "neupan/surface_cost.hpp"
#include "neupan/stage_timing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace neupan {

namespace {

int sampledIndex(int i, int n, int m) {
  if (m >= n) return i;
  return m == 1 ? 0 : static_cast<int>(static_cast<double>(i)*(n-1)/(m-1));
}

// Port of neupan.util.downsample_decimation: uniform index sampling.
Mat2X downsampleDecimation(const Mat2X& mat, int m) {
  const int n = static_cast<int>(mat.cols());
  if (m >= n) return mat;
  Mat2X out(2, m);
  for (int i = 0; i < m; ++i) {
    const int idx = sampledIndex(i,n,m);
    out.col(i) = mat.col(idx);
  }
  return out;
}

}  // namespace

PAN::PAN(const Robot& robot, const std::string& dune_checkpoint,
         const NRMPParams& nrmp_params, const Options& opts)
    : robot_(robot),
      dune_(robot, dune_checkpoint),
      nrmp_(robot, nrmp_params),
      opts_(opts) {}

PAN::PointFlow PAN::generatePointFlow(const Mat3X& nom_s,
                                      const Mat2X& points,
                                      const Mat2X* point_velocities, double scan_age,
                                      const Mat2X* speed_growth,
                                      const std::vector<DynamicPrediction::OccludedArc>* occluded) const {
  // NeuPAN point flow: stage i uses p+i*dt*v. Stage zero remains the current
  // scan, so the measured-distance hard stop is not a future occupancy test.
  const Mat2X obs = downsampleDecimation(points, opts_.dune_max_num);
  Mat2X velocity=Mat2X::Zero(2,obs.cols());
  if (point_velocities) {
    if (point_velocities->cols()!=points.cols() || !point_velocities->allFinite())
      throw std::invalid_argument("point velocity shape/value mismatch");
    velocity=downsampleDecimation(*point_velocities,opts_.dune_max_num);
  }

  PointFlow pf;
  pf.point_flow.reserve(robot_.T + 1);
  pf.obs_points.reserve(robot_.T + 1);
  pf.R.reserve(robot_.T + 1);

  Mat2X growth;
  if (speed_growth) growth=downsampleDecimation(*speed_growth,opts_.dune_max_num);
  std::vector<int> moving;
  if (opts_.flow_time_band>0.)
    for (int j=0;j<velocity.cols();++j)
      if (velocity.col(j).squaredNorm()>1e-6) moving.push_back(j);
  for (int i = 0; i <= robot_.T; ++i) {
    const Vec2 trans = nom_s.col(i).head<2>();
    const double theta = nom_s(2, i);
    Mat22 R;
    R << std::cos(theta), -std::sin(theta), std::sin(theta), std::cos(theta);

    // Preserve stage zero exactly for the independent measured-distance stop.
    // A surface can arrive earlier or later than its fitted constant velocity
    // suggests. Only add local time hypotheses for moving returns at this stage.
    const double time=i*robot_.dt+(i && opts_.compensate_scan_age ? scan_age : 0.);
    pf.obs_points.push_back(obs+time*velocity);
    if (i && !moving.empty()) {
      auto& stage=pf.obs_points.back();
      stage.conservativeResize(2,obs.cols()+2*moving.size());
      int col=obs.cols();
      for (int j:moving) {
        const double band=std::min(time,opts_.flow_time_band);
        stage.col(col++)=obs.col(j)+(time-band)*velocity.col(j);
        stage.col(col)=obs.col(j)+(time+band)*velocity.col(j);
        if (speed_growth) stage.col(col)+=time*growth.col(j);
        ++col;
      }
    }
    if (i && occluded && !occluded->empty()) {
      auto& stage=pf.obs_points.back();
      int col=stage.cols();
      constexpr int rays=16;
      // Keep temporal uncertainty in the forward hypothesis across a
      // brief visibility gap. The measured cloud is always stage zero.
      const double lead=std::min(time,opts_.flow_time_band);
      stage.conservativeResize(2,col+rays*occluded->size()*(lead>0. ? 2 : 1));
      for (const auto& arc:*occluded) {
        const Vec2 at=arc.center+time*arc.velocity;
        for (int j=0;j<rays;++j) {
          const double a=2.*std::acos(-1.)*j/rays;
          const Vec2 point=at+arc.radius*Vec2(std::cos(a),std::sin(a));
          stage.col(col++)=point;
          if (lead>0.) stage.col(col++)=point+lead*arc.velocity;
        }
      }
    }
    pf.point_flow.push_back(R.transpose() * (pf.obs_points.back().colwise() - trans));
    pf.R.push_back(R);
  }
  return pf;
}

bool PAN::stopCriteria(const Mat3X& nom_s, const Mat2X& nom_u,
                       const DUNE::Output* dune_out) {
  if (!prev_) {
    prev_ = Prev{nom_s, nom_u, {}, {}};
    if (dune_out) {
      prev_->mu_list = dune_out->mu_list;
      prev_->lam_list = dune_out->lam_list;
    }
    return false;
  }

  double diff;
  // Coasting tracks populate only future stages. With no real returns
  // in either first stage, compare the control and state iterates instead
  // of normalizing the dual residual by zero common measurements.
  if (!dune_out || prev_->mu_list.empty() || !prev_->mu_list.front().cols() ||
      !dune_out->mu_list.front().cols()) {
    diff = (nom_s - prev_->nom_s).squaredNorm() +
           (nom_u - prev_->nom_u).squaredNorm();
  } else {
    const int effect_num =
        std::min({static_cast<int>(dune_out->mu_list[0].cols()),
                  static_cast<int>(prev_->mu_list[0].cols()),
                  nrmp_.params().max_num});
    // upstream: norm(cat(mu_list)[:, :effect_num] - prev) / effect_num
    double mu_sq = 0.0, lam_sq = 0.0;
    for (size_t i = 0; i < dune_out->mu_list.size(); ++i) {
      mu_sq += (dune_out->mu_list[i].leftCols(effect_num) -
                prev_->mu_list[i].leftCols(effect_num))
                   .squaredNorm();
      lam_sq += (dune_out->lam_list[i].leftCols(effect_num) -
                 prev_->lam_list[i].leftCols(effect_num))
                    .squaredNorm();
    }
    diff = mu_sq / (static_cast<double>(effect_num) * effect_num) +
           lam_sq / (static_cast<double>(effect_num) * effect_num);
  }

  prev_ = Prev{nom_s, nom_u, {}, {}};
  if (dune_out) {
    prev_->mu_list = dune_out->mu_list;
    prev_->lam_list = dune_out->lam_list;
  }
  return diff < opts_.iter_threshold;
}

PAN::Output PAN::forward(Mat3X nom_s, Mat2X nom_u, const Mat3X& ref_s,
                         const Vec& ref_us, const Mat2X& points,
                         const Vec2* applied_command, double command_dt,
                         const Vec2* applied_acceleration,
                         const Mat2X* point_velocities, double scan_age,
                         const Mat2X* speed_growth,
                         const std::vector<DynamicPrediction::OccludedArc>* occluded,
                         const std::vector<DynamicPrediction::Surface>* surfaces,
                         const WheelFeedback* feedback) {
  if (!std::isfinite(scan_age) || scan_age<0.) throw std::invalid_argument("invalid scan age");
  if (point_velocities && (point_velocities->cols()!=points.cols() || !point_velocities->allFinite()))
    throw std::invalid_argument("point velocity shape/value mismatch");
  if (speed_growth && (!point_velocities || speed_growth->cols()!=points.cols() || !speed_growth->allFinite()))
    throw std::invalid_argument("speed growth shape/value mismatch");
  const bool coasting=occluded && !occluded->empty();
  if (coasting) {
    for (const auto& arc:*occluded) {
      if (!arc.center.allFinite() || !arc.velocity.allFinite() ||
          !std::isfinite(arc.radius) || arc.radius<=0.)
        throw std::invalid_argument("invalid occluded surface");
    }
  }
  Output out;
  const auto& p=nrmp_.params();
  if(p.extent_variance>0.)
    nrmp_.setExtentMass(SurfaceCost::extentMass(robot_,nom_s.col(0).head<2>(),p,surfaces,occluded));
  // Observe the last issued command exactly once per control tick, not
  // once per convexification iteration.
  Vec2 reachable=Vec2::Zero();
  if(p.steering_memory) reachable=nrmp_.observeCommand(applied_command,command_dt,feedback);
  // A newly visible surface has both unknown motion and registration
  // error from the moving observer. Add independent variances before
  // contracting with elapsed observation time. Never change the cloud,
  // measured speeds or the reference supplied to PAN.
  double initial_sigma=opts_.initial_sigma;
  if(feedback && opts_.registration_sigma>0.) {
    const double lever=robot_.vertices.cwiseAbs().rowwise().maxCoeff().norm();
    const double rate=std::hypot(feedback->now.x(),lever*feedback->now.y());
    initial_sigma=std::hypot(initial_sigma,opts_.registrationNoise(rate));
  }
  const Vec3 observer=nom_s.col(0);
  SurfaceCost hulls(robot_,surfaces,occluded,scan_age,opts_.flow_time_band,opts_.flow_sigma,opts_.track_sigma,opts_.velocity_sigma,opts_.radius_sigma,initial_sigma,&p,opts_.radius_scale,
                    &observer,feedback?feedback->now.x():0.);
  const Mat2X* center=nrmp_.shiftPrevious(prev_?&prev_->nom_u:nullptr,command_dt);
  if(feedback)hulls.sampleInertia(nom_s.col(0),feedback->now,p);
  hulls.sampleCloud(points,point_velocities,scan_age,nom_s.col(0).head<2>(),p);
  if (robot_.kinematics==Kinematics::DualAckermann && applied_command && opts_.seed_heading>0.)
    out.seed_heading=hulls.initialize(nom_s,nom_u,ref_s,ref_us,points,point_velocities,
                                     *applied_command,applied_acceleration,p,opts_.seed_heading,feedback,opts_.extended_search,opts_.refine_rounds,command_dt,opts_.absolute_basis,opts_.curvature_basis,p.steering_memory?&reachable:nullptr,opts_.sample_clock,opts_.sample_slew,
                                     p.steering_step>0.?&nrmp_.steeringAngles():nullptr,center,nrmp_.drivePenalty());
  out.min_distance = std::numeric_limits<double>::infinity();
  // If the very first NRMP solve fails to converge we keep these
  // rather than propagating a garbage iterate from OSQP.
  out.opt_s = nom_s;
  out.opt_u = nom_u;

  for (int i = 0; i < opts_.iter_num; ++i) {
    std::vector<Mat> fa_list;
    std::vector<Vec> fb_list;
    std::optional<DUNE::Output> dune_out;
#ifdef NEUPAN_STAGE_TIMING
    auto& stage = timing::iterations.emplace_back();
    auto stamp = timing::Clock::now();
#endif

    // Run future-only point flow even when the latest measured cloud
    // is empty. Stage zero stays empty, including the hard-stop input.
    if (points.cols()>0 || coasting) {
      const PointFlow pf = generatePointFlow(nom_s,points,point_velocities,scan_age,speed_growth,
                                             occluded);
#ifdef NEUPAN_STAGE_TIMING
      stage.flow = timing::elapsed(stamp);
      stamp = timing::Clock::now();
#endif
      dune_out = dune_.forward(pf.point_flow, pf.R, pf.obs_points, opts_.flush_denormals);
#ifdef NEUPAN_STAGE_TIMING
      stage.dune = timing::elapsed(stamp);
#endif
      out.min_distance = dune_out->min_distance;
      if (i==0) {
        out.measured_distances=Vec::Constant(points.cols(),std::numeric_limits<double>::infinity());
        for (int j=0; j<dune_out->measured_distances.size(); ++j)
          out.measured_distances(sampledIndex(j,points.cols(),opts_.dune_max_num))=dune_out->measured_distances(j);
      }
      out.dune_points = pf.obs_points[0];
#ifdef NEUPAN_STAGE_TIMING
      stamp = timing::Clock::now();
#endif
      nrmp_.buildFaFb(dune_out->mu_list, dune_out->lam_list,
                      dune_out->sort_point_list, fa_list, fb_list);
      if (robot_.kinematics==Kinematics::DualAckermann) {
        // With mu fixed, lambda=-R G' mu rotates with the footprint.
        // Include d(lambda.(x-p))/d(yaw) about the current PAN iterate.
        // Treating a rotating corner as a translating one gives false
        // longitudinal gradients in short-radius wall departures.
        for (int t=0;t<int(fa_list.size());++t) {
          auto& fa=fa_list[t];
          const auto& pts=dune_out->sort_point_list[t+1];
          fa.conservativeResize(Eigen::NoChange,3);
          if (pts.cols()==0) {fa.col(2).setZero();continue;}
          for (int j=0;j<fa.rows();++j) {
            const Vec2 delta=nom_s.col(t+1).head<2>()-pts.col(j<pts.cols()?j:0);
            fa(j,2)=fa(j,0)*delta.y()-fa(j,1)*delta.x();
            fb_list[t][j]+=fa(j,2)*nom_s(2,t+1);
          }
          hulls.merge(t,nom_s.col(t+1),fa,fb_list[t]);
        }
      }
#ifdef NEUPAN_STAGE_TIMING
      stage.coefficients = timing::elapsed(stamp);
#endif
      out.nrmp_points = dune_out->sort_point_list[0].leftCols(
          std::min<int>(nrmp_.params().max_num,
                        static_cast<int>(dune_out->sort_point_list[0].cols())));
    } else {
      nrmp_.buildFaFb({}, {}, {}, fa_list, fb_list);
#ifdef NEUPAN_STAGE_TIMING
      stage.coefficients = timing::elapsed(stamp);
#endif
    }

#ifdef NEUPAN_STAGE_TIMING
    stamp = timing::Clock::now();
#endif
    NRMP::Density density;
    if (p.hasOccupancyCost()) {
      density.reserve(robot_.T);
      RateForecast measured(robot_,p,(hulls.measureResponse(p) && applied_command)?feedback:nullptr,
                            command_dt,true);
      Vec3 actual=nom_s.col(0);
      for (int k=0;k<robot_.T;++k) {
        Vec2 defect=Vec2::Zero();
        if(measured.enabled) {
          const Vec2 old=k ? Vec2(nom_u.col(k-1)) : *applied_command;
          actual=robot_.predict(actual,measured.mean(robot_,p,old,nom_u.col(k)));
          defect=(actual-nom_s.col(k+1)).head<2>();
        }
        density.push_back(hulls.poseCost(k,nom_s.col(k+1),p,ref_us(k),
                                         measured.enabled?&defect:nullptr));
      }
      if (p.hasContinuation())
        density.push_back(hulls.integrate(robot_.T,p.extrapolate(nom_s,robot_.T,robot_.dt),p));
    }
    const NRMP::Result res =
        nrmp_.solve(nom_s, nom_u, ref_s, ref_us, fa_list, fb_list,
                    applied_command, command_dt, applied_acceleration,feedback,density.empty() ? nullptr : &density);

#ifdef NEUPAN_STAGE_TIMING
    stage.optimization = timing::elapsed(stamp);
    stage.status = res.status;
#endif
    out.solver_status = res.status;

    // A non-converged OSQP solve can return a point that violates the hard
    // speed/acceleration box. Keep the last accepted plan instead.
    if (!res.success) break;
    out.solved = true;

    nom_s = res.s;
    nom_u = res.u;
    if (opts_.nonlinear_rollout && applied_command &&
        robot_.kinematics==Kinematics::DualAckermann && i+1<opts_.iter_num) {
      // Remove the linearization defect before the following DUNE and
      // NRMP iteration. The final command and record remain the QP output.
      RateForecast response(robot_,p,feedback,command_dt);
      for (int k=0;k<robot_.T;++k) {
        MotionKernel kernel(k,robot_.dt,p,*applied_command,feedback);
        kernel.responseModel(k,robot_,p,feedback,command_dt);
        const Vec2 old=k?Vec2(nom_u.col(k-1)):*applied_command;
        nom_s.col(k+1)=robot_.predict(nom_s.col(k),response.mix(robot_,p,old,nom_u.col(k),kernel.motion(nom_u,k)));
      }
    }
    out.opt_s = res.s;
    out.opt_u = res.u;
    out.opt_d = res.d;

    const bool converged=stopCriteria(nom_s, nom_u, dune_out ? &*dune_out : nullptr);
    if (converged) break;
  }
  return out;
}

}  // namespace neupan
