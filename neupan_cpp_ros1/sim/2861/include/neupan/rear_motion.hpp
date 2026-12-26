// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include "neupan/types.hpp"

namespace neupan {

struct MotionClearance {
  double stop_distance = std::numeric_limits<double>::infinity();
  double rear_sweep = std::numeric_limits<double>::infinity();
  double rear_closing_speed = 0.;
  int separating = 0;
};

// Full-resolution measured points, including points skipped by DUNE decimation.
// This guard never removes measurements from tracking or the QP. The only
// exemption from a proximity stop is a separated return behind the back face
// while both the executed and proposed motion are straight and pulling away.
inline MotionClearance motionClearance(
    const Vec3& state, const Mat2X& points, const Mat2X* velocities,
    const Vec& dune_distances, const Vec2& executed, const Vec2& proposed,
    double length, double width, double threshold, double scan_age,
    double preview, bool rolling) {
  MotionClearance result;
  const double a=length*.5, b=width*.5;
  const double c=std::cos(state.z()), s=std::sin(state.z());
  Mat22 local;
  local << c,s,-s,c;
  const bool straight=rolling && executed.x()>.01 && proposed.x()>.01 &&
      std::max(std::abs(executed.y()),std::abs(proposed.y()))<.003;
  auto gap=[&](const Vec2& p) {
    return std::hypot(std::max(0.,std::abs(p.x())-a),std::max(0.,std::abs(p.y())-b));
  };
  for (Eigen::Index i=0; i<points.cols(); ++i) {
    const Vec2 p=local*(points.col(i)-state.head<2>());
    const double d=gap(p);
    const double learned=dune_distances.size()==points.cols() ? dune_distances(i) :
        std::numeric_limits<double>::infinity();
    Vec2 velocity=Vec2::Zero();
    if (velocities && velocities->cols()==points.cols()) velocity=local*velocities->col(i);
    if (p.x() < -a && std::abs(p.y())<=b+threshold)
      result.rear_closing_speed=std::max(result.rear_closing_speed,velocity.x()-executed.x());
    const Vec2 current=p+velocity*scan_age;
    const double forward=std::min(executed.x(),proposed.x());
    if (straight && p.x() < -a-.01 && current.x() < -a-.01 &&
        forward > velocity.x()+.003 &&
        std::abs(p.y())<=b && std::abs(current.y())<=b &&
        std::abs(current.y()+velocity.y()*preview)<=b) {
      ++result.separating;
      continue;
    }
    result.stop_distance=std::min({result.stop_distance, d, learned});
    if (p.x()>=0. || (std::abs(executed.y())<.003 && std::abs(proposed.y())<.003))
      continue;
    // A rolling turn sweeps the two back corners on different radii.
    // Check both measured and requested curvature, in the scan's world frame.
    for (const Vec2& u : {executed, proposed}) {
      if (std::abs(u.y())<.003) continue;
      const double speed=velocity.norm()+std::abs(u.x())+std::hypot(a,b)*std::abs(u.y());
      if (gap(current)>threshold+speed*preview) continue;
      const int samples=std::max(1,int(std::ceil(preview/.025)));
      const double dt=preview/samples, radius=u.x()/u.y();
      for (int j=0; j<=samples; ++j) {
        const double t=j*dt, cs=std::cos(u.y()*t), sn=std::sin(u.y()*t);
        const Vec2 rel=current+t*velocity-Vec2(radius*sn,radius*(1.-cs));
        const Vec2 q(cs*rel.x()+sn*rel.y(), -sn*rel.x()+cs*rel.y());
        // Bound motion between neighbouring samples by half the interval.
        const double swept=std::max(0., gap(q)-.5*speed*dt);
        result.rear_sweep=std::min(result.rear_sweep,swept);
        result.stop_distance=std::min(result.stop_distance,swept);
      }
    }
  }
  return result;
}
}  // namespace neupan
