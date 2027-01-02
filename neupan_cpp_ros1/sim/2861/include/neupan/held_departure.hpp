// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "neupan/dynamic_prediction.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace neupan {
// A short, revocable permission to follow the solver out of a proximity
// hold. The configured trigger stays in charge before the first stop.
class HeldDeparture {
 public:
  static constexpr double max_speed=.18; // m/s, only while leaving the hold
  static constexpr double minimum_gap=.03; // no departure in the high-risk band
  static constexpr double min_progress=.001;
  // Only for a stationary return alongside the straight part of the body.
  static constexpr double side_floor=.080;
  static constexpr double forecast_dip=.005;
  static constexpr double command_dip=.004;
  static constexpr double lag_dip=.001;
  static constexpr double scan_noise=.01;
  static constexpr int confirmations=3;
  const char* reason="inactive";
  int count=0, near_points=0;
  bool permitted=false;
  double closest=0., min_gain=0., max_dip=0.;

  void reset() { *this=HeldDeparture{}; }
  bool begin(bool held,double stamp,double trigger,double release) {
    permitted=false;checked_=false;near_points=0;closest=min_gain=max_dip=0.;
    if (!held) {
      reset();
      if (std::isfinite(stamp)) last_stamp_=stamp;
      return false;
    }
    if (!std::isfinite(stamp) || stamp<=last_stamp_+1e-7) return reject("scan");
    if (stamp-last_stamp_>.3+1e-7) reject("gap");
    last_stamp_=stamp;
    trigger_=trigger; release_=release;
    reason=pending;
    return true;
  }
  void end() {
    if (!checked_ && reason==pending) reject("no_plan");
  }
  bool needsReview(double gap) const {return gap<release_ || moving_;}
  static Vec2 bounded(Vec2 u) {
    if (u.x()>max_speed) u*=max_speed/u.x();
    return u;
  }

  bool check(const Vec3& pose,const Mat2X& points,const DynamicPrediction::Output& tracks,
             const Mat3X& plan,double dt,double age,const Vec2& measured,const Vec2& command,
             double length,double width,double guard_gap,double response) {
    checked_=true;
    const bool stopped=std::abs(measured.x())<=.003 && std::abs(measured.y())<=.008;
    if (!moving_ && !stopped) return reject("braking");
    if (!pose.allFinite() || !measured.allFinite() || !command.allFinite() ||
        command.x()<.001 || command.x()>max_speed+1e-6 || measured.x()<-.001 ||
        !plan.allFinite() || plan.cols()<3 || !(dt>0.) || !points.cols() ||
        tracks.velocities.cols()!=points.cols() || !points.allFinite() ||
        !tracks.velocities.allFinite() || !(guard_gap>minimum_gap) ||
        tracks.speed_growth.cols()!=points.cols() || !tracks.speed_growth.allFinite() ||
        !(age>=0. && age<=.3 && response>=0. && response<=.3))
      return reject("invalid_or_too_close");

    const double a=.5*length,b=.5*width;
    // Sample both the constrained first command and the optimizer prediction.
    // Coordinates and velocities are all in the planner's corrected scan frame.
    struct Sample {
      double t,c,s;
      Vec2 position;
      Sample(double t_,const Vec3& x):t(t_),c(std::cos(x.z())),s(std::sin(x.z())),position(x.head<2>()) {}
      double gap(const Vec2& point,double a,double b) const {
        const Vec2 d=point-position;
        return std::hypot(std::max(0.,std::abs(c*d.x()+s*d.y())-a),
                          std::max(0.,std::abs(c*d.y()-s*d.x())-b));
      }
    };
    const Sample origin(0.,pose);
    std::vector<Sample> arc,lag,forecast;
    auto sampleArc=[&](std::vector<Sample>& path,const Vec2& motion,double seconds) {
      const int n=std::max(1,int(std::ceil(seconds/.02)));
      path.reserve(n);
      for (int j=1;j<=n;++j) {
        const double t=seconds*j/n,angle=motion.y()*t;
        const double chord=motion.x()*t*(std::abs(angle)<1.e-8?1.:2.*std::sin(angle*.5)/angle);
        const double mid=pose.z()+angle*.5;
        path.emplace_back(t,Vec3(pose.x()+chord*std::cos(mid),pose.y()+chord*std::sin(mid),pose.z()+angle));
      }
    };
    sampleArc(arc,command,.6);
    sampleArc(lag,measured,response);
    Vec3 previous=pose;
    const int sub=std::max(1,int(std::ceil(dt/.02)));
    const int normal_steps=std::min(int(plan.cols()-1),int(std::ceil(.9/dt)));
    // A side hit can stay parallel until the rear corner has passed it.
    const int steps=std::min(int(plan.cols()-1),int(std::ceil(1.2/dt)));
    forecast.reserve(steps*sub);
    for (int k=1;k<=steps;++k) {
      Vec3 delta=plan.col(k)-previous;
      delta.z()=std::remainder(delta.z(),2.*std::acos(-1.));
      for (int j=1;j<=sub;++j)
        forecast.emplace_back((k-1.+double(j)/sub)*dt,previous+delta*(double(j)/sub));
      previous=plan.col(k);
    }

    closest=std::numeric_limits<double>::infinity();
    min_gain=std::numeric_limits<double>::infinity();
    auto safe=[&](const Vec2& point,const Vec2& velocity,double radius,bool static_hit=false) {
      const Vec2 now=point+age*velocity;
      const double gap=origin.gap(now,a,b)-radius;
      if (!(gap>minimum_gap)) return false;
      const bool near=gap<release_;
      closest=std::min(closest,gap);
      if (near) ++near_points;
      const Vec2 d=now-origin.position;
      const bool side=static_hit && near && gap>=side_floor && guard_gap>=side_floor &&
          std::abs(origin.c*d.x()+origin.s*d.y())<a;
      auto separates=[&](const std::vector<Sample>& path,bool require_gain,double allowance,
                         std::size_t limit=std::numeric_limits<std::size_t>::max()) {
        double last=gap, peak=gap;
        const auto n=std::min(limit,path.size());
        for (std::size_t j=0;j<n;++j) {
          const auto& sample=path[j];
          const double next=sample.gap(now+sample.t*velocity,a,b)-radius;
          if (!std::isfinite(next)) return false;
          if (!near) {
            if (next<trigger_) return false;
          } else {
            // Bound the entire dip from the best clearance, never per sample.
            // After leaving the release zone, no re-entry is allowed.
            const double drop=std::min(peak,release_)-next;
            if (drop>1e-7) {
              if (drop>allowance || next<side_floor || peak>=release_ ||
                  next<best_gap_-forecast_dip) return false;
              max_dip=std::max(max_dip,drop);
            }
            peak=std::max(peak,next);
          }
          last=next;
        }
        if (!near || !require_gain) return true;
        min_gain=std::min(min_gain,last-gap);
        return last-gap>=min_progress && last+1e-7>=std::min(peak,release_);
      };
      // Close to the body centre a side point changes from ahead to behind.
      // Bound lag and command drift more tightly than the longer forecast.
      return separates(lag,false,side ? lag_dip : 0.) &&
             separates(arc,!side,side ? command_dip : 0.) &&
             separates(forecast,true,side ? forecast_dip : 0.,(side ? steps : normal_steps)*sub);
    };
    for (Eigen::Index i=0;i<points.cols();++i) {
      // Do not rely on a track moving away to justify a departure.
      const bool fixed=tracks.velocities.col(i).isZero() && tracks.speed_growth.col(i).isZero();
      if (!safe(points.col(i),Vec2::Zero(),0.,fixed)) return reject("scan_sweep");
      if (!tracks.velocities.col(i).isZero() && !safe(points.col(i),tracks.velocities.col(i),0.))
        return reject("motion_sweep");
      if (!tracks.speed_growth.col(i).isZero() &&
          !safe(points.col(i),tracks.velocities.col(i)+tracks.speed_growth.col(i),0.))
        return reject("accelerating");
    }
    // Check the fitted outline on both sides of an occlusion transition.
    // Sparse visible returns alone can miss a closing part of an arc.
    for (const auto& obj:tracks.surfaces)
      if (!safe(obj.center,obj.velocity,obj.radius)) return reject("surface_sweep");
    for (const auto& obj:tracks.occluded)
      if (!safe(obj.center,obj.velocity,obj.radius)) return reject("coast_sweep");
    if (!near_points && guard_gap<release_) return reject("unexplained_stop");
    if (count>0 && closest+scan_noise<best_gap_) return reject("approaching");
    if (!moving_ && !near_points) return reject("ordinary_clear");
    best_gap_=std::max(best_gap_,closest);
    if (count<confirmations) ++count;
    if (count<confirmations) {reason="confirming";return false;}
    reason="separating";
    permitted=moving_=true;
    return true;
  }

 private:
  static constexpr const char* pending="pending";
  bool moving_=false,checked_=false;
  double trigger_=0.,release_=0.,last_stamp_=-1.,best_gap_=0.;
  bool reject(const char* why) {
    reason=why;count=0;moving_=permitted=false;best_gap_=0.;return false;
  }
};
} // namespace neupan
