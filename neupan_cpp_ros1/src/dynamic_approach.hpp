// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include "neupan/neupan_planner.hpp"

namespace fw_mini {
// Feed a reduced reference into the existing optimizer for approaching
// returns. This is a short straight-line extrapolation, not a stop detector.
// Real scan points and measured motion always reach the planner unchanged.
struct ApproachSpeed {
  double gap=std::numeric_limits<double>::infinity();
  double reference=0.;

  void update(const neupan::NeuPANPlanner::Config& cfg,const neupan::Vec3& pose,
              const neupan::Mat2X& points,const neupan::Mat2X& velocities,
              double measured_v,double dt) {
    gap=std::numeric_limits<double>::infinity();
    const double speed=std::max(cfg.ref_speed,measured_v);
    const double c=std::cos(pose.z()),s=std::sin(pose.z());
    for (int i=0;i<points.cols();++i) {
      const neupan::Vec2 v=velocities.col(i);
      if (v.squaredNorm()<std::pow(cfg.dynamic_avoidance.moving_speed,2)) continue;
      const neupan::Vec2 p=points.col(i)-pose.head<2>();
      const double x=c*p.x()+s*p.y(),y=-s*p.x()+c*p.y();
      const double vx=c*v.x()+s*v.y()-speed,vy=-s*v.x()+c*v.y();
      if (x<0. || x*vx+y*vy>=0.) continue;
      for (int k=1;k<=cfg.receding;++k) {
        const double t=k*cfg.step_time;
        const double bx=std::max(0.,std::abs(x+t*vx)-.5*cfg.length);
        const double by=std::max(0.,std::abs(y+t*vy)-.5*cfg.width);
        gap=std::min(gap,std::sqrt(bx*bx+by*by));
      }
    }
    // Begin slowing one reaction + braking distance before the detour
    // clearance. Limit recovery so one quiet frame cannot release the cap.
    const double near=cfg.collision_threshold+cfg.local_avoidance.clearance_margin;
    const double span=speed*cfg.dual.reaction_time+speed*speed/(2.*cfg.dual.braking_acceleration);
    double target=cfg.ref_speed*(.4+.6*std::clamp((gap-near)/std::max(.001,span),0.,1.));
    // Keep the approach reference above the rolling friction region with
    // two control intervals of tracking reserve. Never raise a solver output,
    // a braking command or a zero-speed hold to meet the cruise reference.
    const double minimum=cfg.local_avoidance.min_cruise_speed;
    if (cfg.local_avoidance.enabled && minimum>0.) {
      const double reserve=2.*cfg.step_time*cfg.dual.braking_acceleration;
      target=std::max(target,std::min(cfg.ref_speed,minimum+reserve));
    }
    if (reference<=0.) reference=cfg.ref_speed;
    reference=std::min(target,reference+cfg.dual.braking_acceleration*dt);
  }
};
}  // namespace fw_mini
