// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include "neupan/robot.hpp"

namespace neupan {
// Estimate the mean yaw rate over a sample-and-hold feedback interval
// ending in a kinematic cut-off. Only measured wheel motion is used.
// The previous two velocities and current endpoint define the quadratic
// longitudinal interpolant. The clipped final yaw cannot be used for the
// same purpose, so extrapolate its last two slopes up to the cut-off.
inline std::optional<double> stoppedTurnRate(const Vec2& now,const Vec2& last,
    const Vec2& before,double earlier_yaw_rate,double period,double sample,
    const DualAckermannLimits& d,const Vec2& accel) {
  if (!(sample>0. && period>sample && period<=1.) ||
      std::abs(std::round(period/sample)*sample-period)>1.e-7 ||
      std::abs(now.y())>1.e-6 || now.x()<0. || now.x()>=.001 ||
      last.x()<=.001 || before.x()<=last.x()) return {};
  auto physical=d;
  physical.rolling_steering_limit=d.steering_limit;
  if (std::abs(last.y())<=std::max(accel.y()*period,physical.rollingCurvature()*last.x()))
    return {};
  const double a=(last.x()-before.x())/period;
  const double j=std::clamp((now.x()-last.x()-period*a)/(period*period),
                            -d.linear_jerk,d.linear_jerk);
  const double alpha=std::clamp((last.y()-before.y())/period,-accel.y(),accel.y());
  const double beta=std::clamp((last.y()-2.*before.y()+earlier_yaw_rate)/(period*period),
                               -d.angular_jerk,d.angular_jerk);
  double sum=0.;
  const int n=int(std::round(period/sample));
  for (int i=1;i<n;++i) {
    const double t=i*sample,curve=.5*t*(t+period);
    if (last.x()+a*t+j*curve<.001) break;
    const double w=last.y()+std::clamp(alpha*t+beta*curve,-accel.y()*t,accel.y()*t);
    sum+=std::clamp(w,std::min(0.,last.y()),std::max(0.,last.y()));
  }
  // At the cut-off the final moving sub-sample is uncertain. If the
  // entire correction is within one such sample of the ordinary
  // interpolation, keep the latter. A one-sample rounding change in an
  // ambiguous stop must not set the heading for the next long leg.
  const double linear=.5*(n-1)*last.y();
  if (std::abs(sum-linear)<=std::abs(last.y())) return {};
  return sum/n;
}
} // namespace neupan
