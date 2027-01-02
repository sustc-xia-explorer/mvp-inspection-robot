// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "neupan/robot.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace neupan {

// ROS ticks jitter even when the underlying feedback sampler is regular.
// Quantize only the observer's integration grid, never the elapsed time used
// by the optimizer, odometry, dynamic tracks or steering slew limits. A
// missing tick must not be interpreted as a new, slower controller.
inline int feedbackGrid(double elapsed,double nominal,double sample,const Vec3& lag) {
  if (!(sample>0. && elapsed>0.) || !std::isfinite(elapsed)) return 0;
  const double target=nominal>0. ? nominal : elapsed;
  const double n=std::round(target/sample);
  if (!(n>=1. && n<=12.)) return 0;
  const double period=n*sample;
  if (nominal>0. && std::abs(period-nominal)>1.e-9) return 0;
  const double jitter=std::min(.25*sample,.05*period);
  if (std::abs(elapsed-period)>jitter+1.e-9 ||
      lag.head<2>().maxCoeff()>period || lag.z()>2.*period) return 0;
  return static_cast<int>(n);
}

// A delayed angle observer supplies a hypothesis about drive inhibition.
// Its only inputs are historical commands, elapsed time and body rates.
// Estimate interval motion and check the steering cost's memory consistency.
// Never impose an interlock on the QP.
struct FeedbackAngles {
  Vec2 front=Vec2::Zero();
  bool held=false,valid=false;
  // Invert the symmetric four-wheel kinematics only for two compatible
  // forward twists. Below the field standstill threshold yaw / speed is
  // dominated by sensor noise.
  static std::optional<Vec2> rollingEstimate(const Vec2& motion,const Vec2& adjacent,
                                            double max_change,const DualAckermannLimits& d) {
    if (!motion.allFinite() || !adjacent.allFinite() ||
        motion.x()<.005 || adjacent.x()<.005) return std::nullopt;
    auto angles=[&](const Vec2& u) {
      const double y=.5*d.axle_distance*u.y(),x=.5*d.track_width*u.y();
      return Vec2(std::atan2(y,u.x()-x),std::atan2(y,u.x()+x));
    };
    const Vec2 a=angles(motion),b=angles(adjacent);
    if (a.cwiseAbs().maxCoeff()<=d.steering_limit && b.cwiseAbs().maxCoeff()<=d.steering_limit &&
        (a-b).cwiseAbs().maxCoeff()<=max_change) return a;
    return std::nullopt;
  }
  // After a gap the wheels need not point straight. Seed the beginning of
  // the first usable interval; inhibition and NRMP's dwell checks still run.
  void seedRolling(const Vec2& start,const Vec2& end,double dt,const DualAckermannLimits& d) {
    if (valid || held || !(dt>0.)) return;
    if (auto a=rollingEstimate(start,end,dt*d.steering_rate,d)) front=*a;
  }
  bool inhibited(const Vec2& command,const Vec2& motion,double h,
                 const DualAckermannLimits& d) {
    Vec2 delta=Vec2::Zero();
    if (command.x()>=.001) for(int i=0;i<2;++i) {
      const double vx=command.x()+(i-.5)*d.track_width*command.y();
      delta[i]=std::atan2(.5*d.axle_distance*command.y(),vx)-front[i];
    }
    const double e=delta.cwiseAbs().maxCoeff();
    if (e>12.*M_PI/180.) held=true;
    if (held && (std::abs(motion.x())>.003 || std::abs(motion.y())>.008)) return true;
    const double range=h*d.steering_rate;
    front+=delta.cwiseMax(-range).cwiseMin(range);
    held=held && e-range>2.*M_PI/180.;
    return held;
  }
};

// Estimate the mean twist *between two measured feedback samples*. The
// steering servos need not accept a new drive demand while aligning. There
// is no alignment bit in the planner interface. Compare the unrestricted
// response against one possible interruption, fitted jointly for both axes.
// Measurement innovations drive the fit and large ones reject it entirely.
//
// Call only for a stable period dt with exactly n evenly spaced samples and
// known response lags no greater than one speed or two steering periods.
inline Vec2 fitFeedback(const Vec2& begin,const Vec2& end,const Vec2& older,
    const Vec2& previous,const Vec2& issued,const Vec3& lag,
    const Vec2& vmax,const Vec2& amax,const DualAckermannLimits& d,
    double dt,int n,Vec2& accel,FeedbackAngles* angles=nullptr) {
  const double weight=.5+.5/std::max(1,n);
  const Vec2 linear=begin+weight*(end-begin);
  if (n<1 || n>12 || !(dt>0.)) {accel.setZero();return linear;}
  const double step=dt/n;
  const double new_speed=issued.x()>=.001 ? issued.x():0.;
  const double old_speed=previous.x()>=.001 ? previous.x():0.;
  const double change_v=new_speed>old_speed?lag.x():lag.y();
  const double change_w=lag.z()>dt ? lag.z()-dt : lag.z();
  const Vec2 jerk(d.linear_jerk,d.angular_jerk);
  const double orbit=d.wheelOrbitRadius();
  auto curvature=[](const Vec2& u){return u.x()>=.001 ? u.y()/u.x() : 0.;};
  struct Slice {Vec2 demand;double duration;bool sample;};
  std::array<Slice,14> intervals;
  int count=0;
  double stamp=0.;
  for (int i=1;i<=n;++i) {
    const double target=i*step;
    while (stamp+1.e-9<target) {
      double next=target;
      if (new_speed!=old_speed && change_v>stamp+1.e-9) next=std::min(next,change_v);
      if (change_w>stamp+1.e-9) next=std::min(next,change_w);
      const double speed=stamp+1.e-9<change_v ? old_speed : new_speed;
      const Vec2& turn=lag.z()>dt ? (stamp+1.e-9<change_w ? older : previous)
                                   : (stamp+1.e-9<change_w ? previous : issued);
      Vec2 desired=speed<.001 ? Vec2(0.,0.) : Vec2(speed,speed*curvature(turn));
      const double bound=desired.x()+orbit*std::abs(desired.y());
      if (bound>d.wheel_speed_limit) desired*=d.wheel_speed_limit/bound;
      // Use differences on the time grid; floating cancellation at a delay
      // boundary can invert a near-zero jerk decision.
      const double h=std::round(1.e9*(next-stamp))/1.e9;
      intervals[count++]={desired,h,target-next<1.e-9};
      stamp=next;
    }
  }
  Vec2 best=linear,a_end=Vec2::Zero();
  double error=std::numeric_limits<double>::infinity();
  const Vec2 tolerance=jerk*(step*dt);
  auto consider=[&](int pause,int resume,FeedbackAngles* observer=nullptr) {
    Vec2 rate=begin,a=accel,sum=Vec2::Zero();
    for (int i=0;i<count;++i) {
      const auto& s=intervals[i];
      const bool hold=observer ? observer->inhibited(s.demand,rate,s.duration,d) :
                                    (i>=pause && i<resume);
      const Vec2 target=hold ? Vec2::Zero().eval() : s.demand;
      const double h=s.duration;
      const Vec2 before=rate;
      for (int k=0;k<2;++k) {
        const double e=target[k]-rate[k],da=jerk[k]*h;
        const double aligned=std::max(0.,e>=0. ? a[k] : -a[k]);
        const double brake=aligned*aligned/(2.*jerk[k])+aligned*h;
        const double wanted=std::abs(e)>brake ? std::copysign(amax[k],e) : 0.;
        a[k]=std::clamp(std::clamp(wanted,a[k]-da,a[k]+da),-amax[k],amax[k]);
        double raw=rate[k]+h*a[k];
        if (std::abs(e)<2.*da*h && std::abs(a[k])<=2.*da) {
          raw=target[k];a[k]=0.;
        }
        // A previously requested curvature combined with a new drive
        // speed may exceed the body yaw limit, even after settling.
        rate[k]=std::clamp(raw,k==0 ? 0. : -vmax[k],vmax[k]);
        if (rate[k]!=raw) a[k]=(rate[k]-before[k])/h;
      }
      if (rate.x()<.001) {rate.y()=0.;a.y()=0.;}
      const double wheel=rate.x()+orbit*std::abs(rate.y());
      if (wheel>d.wheel_speed_limit) {
        rate*=d.wheel_speed_limit/wheel;a=(rate-before)/h;
      }
      if (s.sample) sum+=rate;
    }
    const Vec2 innovation=end-rate;
    const double score=innovation.cwiseQuotient(tolerance).squaredNorm();
    if (score<error) {
      error=score;best=sum/n+weight*innovation;a_end=a;
    }
  };
  if (angles) { consider(0,0,angles); angles->valid=true; }
  // A stop removes the final yaw rate. Several different interruption
  // times can therefore have identical endpoint errors while integrating
  // very different angles. Prefer a cut at the delayed change in steering
  // when that change exceeds the alignment threshold. Both inputs here
  // are previously issued commands, not measured steering or pose.
  if (error>1.e-8 && end.x()<.001 && begin.x()>=.001 && lag.z()>dt &&
      older.x()>=.001 && previous.x()>=.001) {
    const auto steer=[&](const Vec2& u,double side) {
      return std::atan2(.5*d.axle_distance*u.y(),u.x()-side*.5*d.track_width*u.y());
    };
    double delta=0.;
    for (double side:{-1.,1.})
      delta=std::max(delta,std::abs(steer(older,side)-steer(previous,side)));
    if (delta>12.*M_PI/180.) {
      double t=0.;
      int cut=0;
      while (cut<count && t+1.e-9<change_w) t+=intervals[cut++].duration;
      consider(cut,count);
    }
  }
  if (error>1.e-8 && begin.isZero(1.e-9) && end.isZero(1.e-9)) consider(0,count);
  if (error>1.e-8) consider(0,0);
  // A contiguous inhibition at either end is the common case. The bounded
  // refinement matters only when the commanded response missed the endpoint.
  for (int i=0;i<count && error>1.e-8;++i)
    for (int j=count;j>i && error>1.e-8;--j) consider(i,j);
  const double trust=std::max(0.,1.-std::sqrt(error));
  // A rejected interval carries measured slope information into the next
  // one. Resetting it to zero during steering alignment overestimates how
  // long the body can keep yawing on the last fraction of a stop.
  const Vec2 slope=(end-begin)/dt;
  accel=(trust*a_end+(1.-trust)*slope).cwiseMin(amax).cwiseMax(-amax);
  if (end.x()<.001 && error>1.e-8) accel.setZero();
  Vec2 mean=linear+trust*(best-linear);
  mean.x()=std::clamp(mean.x(),0.,vmax.x());
  mean.y()=std::clamp(mean.y(),-vmax.y(),vmax.y());
  return mean;
}
}  // namespace neupan
