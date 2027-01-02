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
#include "neupan/feedback_fit.hpp"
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
  // Proximal regularization across consecutive MPC solves. Align the
  // previous primal solution in time, independent of its direction.
  double proximal=0.;
  // Spread of planned speeds around the first executable step. The
  // coefficient follows the same alignment preview as the steering
  // penalty. Both a stationary prediction and constant motion have zero
  // loss. There is no speed floor, desired restart time or extra input.
  double speed_spread_cost=0.,alignment_fraction=0.;
  double spreadWeight(int k,const Vec& speed)const {
    if(k<=0 || speed[k]<=0. || speed[0]<=0.)return 0.;
    return speed_spread_cost*alignment_fraction/(speed.size()-1.);
  }
  double spreadLoss(int k,const Vec& speed,const Mat2X& u)const {
    const double d=u(0,k)-u(0,0);
    return .5*spreadWeight(k,speed)*d*d;
  }
  static Mat2X shiftPrimal(const Mat2X& u,double tick,double dt) {
    const double a=std::clamp(tick/dt,0.,1.);
    Mat2X z=u;
    for(int k=0;k+1<u.cols();++k) z.col(k)+=a*(u.col(k+1)-u.col(k));
    return z;
  }
  double proximalLoss(const Vec2& delta)const {
    return .5*proximal*delta.squaredNorm();
  }
  Vec2 response_weight=Vec2::Zero(); // finite-jerk component of predicted body motion
  Vec2 inertia_blend=Vec2::Zero(); // fixed response model, per axis
  // Static blend of the transport model and a jerk-limited actuator
  // rollout. The delays come from the immutable feedback calibration.
  Vec2 rate_rollout=Vec2::Zero();
  Vec3 rate_delays=Vec3::Zero();
  bool feedback_dynamics=false; // short finite impulse response, calibrated on wheel feedback
  Vec2 lag_s=Vec2::Zero();   // drive and steering transport in the internal model
  double planning_steer=0.;  // constant planning envelope, within mechanical limits
  // Fixed tangent-velocity error in addition to absolute heading error.
  // The former has no direction at the repeated positional endpoint.
  double tangent_weight=0.;
  double reversal_cost=0.,reversal_tau=.56,reversal_resolution=.12;
  double scan_launch_s=0.;
  double scan_footprint=0.; // shortfall at the oriented footprint
  double planar_cost=0.,planar_margin=0.,planar_response=0.;
  double surface_density=0.; // isotropic residual integrated over observed surfaces
  double surface_support=.75; // compact support measured from the body centre
  // Penalty on residual proximity under inertial continuation from the
  // last two predicted positions. No reference extension or extra steps.
  double continuation_time=0.,continuation_density=0.;
  bool hasContinuation() const {return continuation_density>0. && continuation_time>0.;}
  Vec2 extrapolate(const Mat3X& x,int k,double dt)const {
    const double h=continuation_time/dt;
    return x.col(k).head<2>()+h*(x.col(k)-x.col(k-1)).head<2>();
  }
  bool reduce_hypotheses=false;
  double motion_density=0.,motion_spread=.24,motion_tau=.85;
  double inertia_cost=0.,inertia_fraction=.62,inertia_time=.82;
  // Additional contact loss evaluated at a response-corrected pose.
  // The nominal motion model, feedback and limits are independent.
  double response_cost=0.;
  // Soft spatial extent relative to the radius of observed surfaces.
  double axial_density=0.,axial_scale=0.;
  double flow_heading=0.; // proximity weighted directional disagreement
  double broad_density=0.,broad_scale=0.;
  // A long radius with only a partial visible arc gives weaker
  // information about translation of its centre along the tangent.
  // Use a smooth noise floor as the observed support exceeds the
  // axial projections of a body footprint. Never shrink a margin.
  double arc_sigma=0.;
  double frontal_sigma=0.;
  // A measured contour spanning the direction of travel admits the
  // full uncertainty in registration time along that ray. The
  // contribution tapers continuously over one half-width of lateral
  // displacement. This is extra variance, never a visibility filter.
  static double coverMass(double lateral,double radius,double half_width) {
    const double x=std::clamp((std::abs(lateral)-radius)/half_width,0.,1.);
    return (1.-x)*(1.-x)*(1.+2.*x);
  }
  double closing_sigma=0.; // uncertainty of range on a newly encountered surface
  double approachingNoise(const Vec2& d,const Vec2& half,double r,
                          double speed,double prior)const {
    if(!(closing_sigma>0. && speed>0. && d.x()>0.))return prior;
    // Marginalize timing uncertainty over the radial component of the
    // observed ego velocity. Smooth compact support: a translation
    // along the body axis does not close a lateral miss. Retain the
    // isotropic prior on every surface including the rear hemisphere.
    const double y=d.y()/(half.y()+r);
    const double w=std::max(0.,1.-y*y);
    const double projected=speed*d.x()/std::max(1.e-8,d.norm());
    return std::hypot(prior,closing_sigma*w*w*projected);
  }
  double arcNoise(double radius,const Vec2& half,double base)const {
    if(!(arc_sigma>base))return base;
    const double side=half.maxCoeff(), transverse=half.minCoeff();
    if(!(transverse>0.))return base;
    const double x=std::clamp((radius*radius-side*side)/(transverse*transverse),0.,1.);
    const double w=x*x*(3.-2.*x);
    return (1.-w)*base+w*arc_sigma;
  }
  double contact_band=0.,contact_diffusion=0.;
  double onset_boost=0.,flow_speed_limit=0.;
  double onset_band=0.;
  double exposure_pair=0.;
  double exposure_cost=0.,exposure_s=0.; // possible delay while the track continues moving
  double flow_turn_mix=0.; // curved vs straight velocity trend in the second hypothesis
  double contact_cost=0.,contact_margin=.08,trend_gain=0.;
  bool hasOccupancyCost() const {return planar_cost>0. || scan_footprint>0. || flow_heading>0. || axial_density>0. || broad_density>0. || surface_density>0. || motion_density>0. || contact_cost>0. || hasContinuation();}
  double headingNorm(double vref) const {
    return std::hypot(q_s.z(),tangent_weight*vref);
  }
  // Isotropic pseudo-Huber loss on XY tracking. The quadratic surrogate
  // is tangent at the PAN iterate and majorizes the same fixed loss.
  double tracking_scale=0.;
  // Geometric contribution to spatial tracking variance. This is a
  // single smooth pose objective, evaluated on the original samples.
  double extent_variance=0.,extent_mass=1.;
  Vec3 stateMetric()const {
    Vec3 q=q_s;
    if(extent_variance>0.)q.head<2>()/=std::sqrt(1.+extent_variance*extent_mass);
    return q;
  }
  double spatialScale()const {
    return extent_variance>0. ? tracking_scale/std::sqrt(1.+extent_variance*extent_mass) : tracking_scale;
  }
  // Additional position residuals use only the original arc samples.
  // Preserve the robust loss near the line. Far from it use a squared
  // normal error beyond the robust scale, so its gradient can grow.
  // A turn has greater quadrature weight in proportion to the change
  // of its unit tangent. Both terms are convex in the predicted XY.
  double cross_track=0.,turn_tracking=0.,along_track=0.;
  struct PathLoss {
    double loss=0.;
    Vec2 grad=Vec2::Zero();
    Mat22 hess=Mat22::Zero();
  };
  PathLoss pathLoss(const Mat3X& ref,int t,const Vec2& xy) const {
    PathLoss z;
    if (!(along_track>0. || cross_track>0. || turn_tracking>0.) || t<=0) return z;
    const Vec2 d=(ref.col(t)-ref.col(t-1)).head<2>();
    const double length=d.norm();
    if (length<1.e-7) return z;
    const Vec2 e=xy-ref.col(t).head<2>(),n(-d.y()/length,d.x()/length);
    const double lateral=n.dot(e);
    const double excess=lateral-std::clamp(lateral,-tracking_scale,tracking_scale);
    if (cross_track>0. && excess!=0.) {
      z.loss=.5*cross_track*excess*excess;
      z.grad=cross_track*excess*n;
      z.hess=cross_track*(n*n.transpose());
    }
    // Decouple longitudinal progress from the robust spatial residual.
    // A lateral displacement can saturate the latter even with substantial
    // remaining longitudinal error. The tangent comes only from adjacent
    // original path samples. This is symmetric in lag and lead.
    if (along_track>0.) {
      const Vec2 h=d/length;
      const double u=h.dot(e);
      const double longitudinal=along_track*extent_mass;
      z.loss+=.5*longitudinal*u*u;
      z.grad+=longitudinal*u*h;
      z.hess+=longitudinal*(h*h.transpose());
    }
    if (turn_tracking>0. && t+1<ref.cols()) {
      const Vec2 b=(ref.col(t+1)-ref.col(t)).head<2>();
      if (b.squaredNorm()>1.e-14) {
        const double bend=std::max(0.,1.-d.dot(b)/(length*b.norm())-1.e-12);
        const double factor=turn_tracking*bend;
        z.loss+=.5*factor*e.squaredNorm();
        z.grad+=factor*e;
        z.hess.diagonal().array()+=factor;
      }
    }
    return z;
  }
  double positionSlope(double r2)const {
    const double scale=spatialScale();
    return scale>0. ? 1./std::sqrt(1.+r2/(scale*scale)) : 1.;
  }
  double positionLoss(double r2)const {
    const double scale=spatialScale();
    return scale>0. ? 2.*r2/(1.+std::sqrt(1.+r2/(scale*scale))) : r2;
  }
  // Squared XY residual at the same stationary endpoint, with
  // delayed wheel travel included in the predicted state only.
  double coast_cost=0.,coast_time=.18;
  Vec2 coastPoint(const Mat3X& poses,int k,double dt) const {
    return poses.col(k).head<2>()+(coast_time/dt)*(poses.col(k)-poses.col(k-1)).head<2>();
  }
  // A repeated endpoint is a position target, not evidence the vehicle
  // can already stop there. When it lies inside the minimum rolling circle
  // or behind the heading, the linearized position gradient alone may
  // select zero motion forever. Shift the repeated-stage loss towards the
  // missing change in bearing. This value never changes the reference XY,
  // obstacle costs, cone, measured speed, command or arrival test.
  double goal_bearing=0.,goal_radius=0.,goal_room=0.;
  struct Dock {
    double position,angle=0.,target=0.;
    double room=0.,radius=0.,support=0.;
    // Signed distance to the boundary of the forward turning circle.
    // At maximum curvature the centre does not move. A bearing residual
    // alone can therefore favour a periodic orbit about the destination.
    // Penalize trapping the destination inside a predicted circle, using
    // a positive-semidefinite Gauss-Newton term for the QP.
    double residual(const Vec3& pose,const Vec2& goal,Vec3* jac=nullptr) const {
      if (jac) jac->setZero();
      if (room<=0.) return 0.;
      const Vec2 h(std::cos(pose.z()),std::sin(pose.z()));
      const Vec2 centre=pose.head<2>()+radius*Vec2(-h.y(),h.x());
      const Vec2 d=centre-goal;
      const double len=d.norm();
      if (len>=support) return 0.;
      if (jac) {
        const Vec2 n=len>1.e-8 ? Vec2(d/len) : h;
        *jac=Vec3(-n.x(),-n.y(),radius*n.dot(h));
      }
      return support-len;
    }
    double reachLoss(const Vec3& x,const Vec2& g)const {
      const double z=residual(x,g);
      return .5*room*z*z;
    }
    double loss(double yaw) const { return angle*(yaw-target)*(yaw-target); }
  };
  Dock dock(const Robot& robot,const Vec3& x,const Mat3X& ref,const Vec& speed) const {
    Dock cost{goal_cost};
    if (!(goal_bearing>0. && goal_radius>0.) ||
        robot.kinematics!=Kinematics::DualAckermann || speed.size()==0 ||
        speed(speed.size()-1)!=0.) return cost;
    const Vec2 v=ref.col(ref.cols()-1).head<2>()-x.head<2>();
    const double distance=v.norm();
    if (distance<=goal_radius) return cost;
    const double theta=std::remainder(std::atan2(v.y(),v.x())-x.z(),2.*M_PI);
    const double r=1./robot.dual.rollingCurvature();
    const double ahead=distance*std::cos(theta),side=distance*std::abs(std::sin(theta));
    const double miss=std::max(-ahead,r-std::hypot(ahead,side-r));
    const double fraction=std::clamp((miss/goal_radius-.55)/.45,0.,1.);
    const double mix=fraction*fraction*(3.-2.*fraction);
    cost.position=goal_cost*(1.-mix);
    cost.target=x.z()+theta;
    cost.angle=goal_bearing*mix;
    cost.room=goal_room;
    cost.radius=std::copysign(r,theta);
    cost.support=r-.62*goal_radius;
    return cost;
  }
  // Dissipation at repeated arc endpoints. Penalize residual wheel
  // motion over the stationary part of the horizon. A short quadratic
  // preview smooths the transition and gives delayed actuation time to
  // settle. The reference speed, arc positions and stop radius stay fixed.
  double goal_motion=0.,goal_preview=0.;
  // Reference-relative excess kinetic energy on terminal horizons.
  // The spatial radius and the reference sequence remain unchanged.
  // Account for lateral displacement so an offset from a repeated goal
  // still permits a forward approach. The loss never rewards speeding up.
  double capture_cost=0.;
  struct Capture {
    double loss=0.,grad=0.,hess=0.;
  };
  Capture capture(const Robot& r,const Vec& speed,const Mat3X& ref,
                  const Vec3& start,int k,double v)const {
    if(!(capture_cost>0.) || r.kinematics!=Kinematics::DualAckermann ||
        !speed.size() || speed[speed.size()-1]!=0.)return {};
    const double a=r.acce_bound.x()/r.dt;
    if(!(a>0. && r.dual.linear_jerk>0.))return {};
    const double tau=lag_s.x()+.5*(r.dt+a/r.dual.linear_jerk);
    const double distance=std::sqrt((ref.col(k)-ref.col(ref.cols()-1)).head<2>().squaredNorm()+
                                    (start-ref.col(0)).head<2>().squaredNorm());
    const double t=a*tau;
    const double excess=v-2.*a*distance/(std::sqrt(t*t+2.*a*distance)+t);
    // Smooth positive part and Gauss-Newton approximation.
    const double eps=.02;
    const double scale=std::hypot(excess,eps);
    const double y=.5*(excess+scale);
    const double h=y/scale;
    return {.5*capture_cost*y*y,capture_cost*y*h,capture_cost*h*h};
  }
  Vec2 stopWeights(const Robot& r,const Vec& speed,int k) const {
    if (!(goal_motion>0.) || r.kinematics!=Kinematics::DualAckermann ||
        speed.size()==0 || speed[speed.size()-1]!=0.) return Vec2::Zero();
    int j=k;
    while (j<speed.size() && speed[j]!=0.)++j;
    const double f=j==k ? 1. : goal_preview>0. ?
      std::max(0.,1.-(j-k)*r.dt/goal_preview) : 0.;
    const double radius=r.dual.wheelOrbitRadius();
    return (goal_motion*f*f)*Vec2(1.,radius*radius);
  }
  double stoppingLoss(const Robot& r,const Vec& speed,int k,const Vec2& u) const {
    return .5*stopWeights(r,speed,k).dot(u.cwiseAbs2());
  }
  double goal_cost=0.;       // residual to the physical endpoint at stationary samples
  double end_cost=0.;         // squared XY error at final prediction stage
  Vec2 control_change_weight = Vec2::Zero();  // 0 keeps the original Python objective
  Vec2 acceleration_change_weight = Vec2::Zero();  // soft jerk cost per change in acceleration
  double yaw_rate_weight = 0.;  // quadratic angular rate cost for dual Ackermann
  // Smooth change of wheel angles on the whole horizon. The denominator
  // regularization gives a bounded derivative when both controls are zero.
  double wheel_change=0.,wheel_regularizer=.14;
  // Fourth power of front wheel angular increments normalized by the
  // available change per step. Same coefficients over the whole rollout.
  double wheel_quartic=0.;
  double wheelSlope(double e,double travel) const {
    const double ratio=e/travel;
    return .5*(wheel_change+wheel_quartic*ratio*ratio);
  }
  double orientation(const Vec2& u,const DualAckermannLimits& d,int side,
                     Vec2* gradient=nullptr) const {
    const double m=std::hypot(u.x(),wheel_regularizer);
    const double a=d.axle_distance*.5,b=side*d.track_width*.5;
    const double x=m+b*u.y(),y=a*u.y();
    if(gradient) *gradient=Vec2(-y*u.x()/m,a*m)/(x*x+y*y);
    return std::atan2(y,x);
  }
  double wheelCost(const Vec2& u,const Vec2& prev,const DualAckermannLimits& d,double dt=.15) const {
    double J=0.;
    for(int sign:{-1,1}) {
      const double e=orientation(u,d,sign)-orientation(prev,d,sign);
      J+=.25*wheel_change*e*e;
      if(wheel_quartic>0.) {
        const double v=e*e/(d.steering_rate*dt);
        J+=.125*wheel_quartic*v*v;
      }
    }
    return J;
  }
  // A zero wheel-speed vector has no defined direction. Add a small
  // vector along the estimated *existing* wheel heading so that holding
  // still costs exactly zero and tiny steering increments stay smooth.
  double steering_step=0.,steering_epsilon=.04;
  double stepAngle(const Vec2& u,const DualAckermannLimits& d,int side,
                   double alpha,Vec2* grad=nullptr)const {
    const double a=.5*d.axle_distance,b=.5*d.track_width*side;
    const double c=std::cos(alpha),s=std::sin(alpha);
    const double vx=u.x()+b*u.y(),vy=a*u.y();
    const double x=steering_epsilon+c*vx+s*vy,y=c*vy-s*vx;
    if (grad) *grad=Vec2(-s*x-c*y,(a*c-b*s)*x-(b*c+a*s)*y)/
                      std::max(1.e-14,x*x+y*y);
    return std::atan2(y,x);
  }
  double steeringCost(const Vec2& u,const DualAckermannLimits& d,
                      const Vec2& angles)const {
    double cost=0.;
    for(int i=0;i<2;++i) {
      const double e=stepAngle(u,d,2*i-1,angles[i]);
      cost+=.25*steering_step*e*e;
    }
    return cost;
  }
  bool steering_memory=false,alignment_memory=false;
  double alignment_sync_s=0.;
  double turn_slew_linear=0.,alignment_preview=0.,alignment_scale=1.;
  double alignment_angle=0.,alignment_effort=0.;
  Vec2 angleBand(const DualAckermannLimits& d,const Vec2* before,double dt) const {
    const double K=d.rollingCurvature();
    if (!before || before->x()<(turn_slew_linear>0.?.001:.003) || dt<=0.) return Vec2(-K,K);
    const double a=.5*d.axle_distance,b=.5*d.track_width;
    const double angle=std::atan2(a*before->y(),before->x()-b*std::abs(before->y()));
    const auto k=[&](double alpha) {
      const double t=std::tan(std::clamp(alpha,-d.rolling_steering_limit,d.rolling_steering_limit));
      return t/(a+b*std::abs(t));
    };
    return Vec2(k(angle-d.steering_rate*dt),k(angle+d.steering_rate*dt));
  }
  double turn_slew_weight = 0.; // cost of exceeding inner-wheel slew in a tight turn
  bool check_jerk_horizon = false;  // reserve all control ticks until acceleration can unwind
  bool check_next_tick = false;  // command period shorter than the prediction grid
  bool compact_qp = false;       // omit redundant slack lower bounds
  bool relative_state_qp = false; // optimize pose increments about the measured pose
  // Residual imbalance needed to refactor the ADMM system. Does not
  // modify the absolute or relative termination tolerances. Zero uses OSQP defaults.
  double adaptive_rho_ratio = 0.;
  double solver_eps = 1e-5;      // OSQP absolute and relative residual tolerances
  int solver_max_iter = 10000;   // accept Solved only, even at the iteration limit
};

// Prediction of the two front steering angles at the next steering
// command boundary. Fixed transport delay shifts all such boundaries by
// the same amount. The rear targets are reflected. No environment, path,
// or scenario input. Zero drive holds steering in the finite model.
struct SteeringMemory {
  Vec2 angles=Vec2::Zero();
  // Optional observer for the finite plant's steering interlock. While
  // the wheels are braking for a large change, the steering servo is held.
  // Use measured body rates as a sample-and-hold estimate of this interval.
  // The observer predicts steering state only: it cannot set a drive input.
  bool aligning=false;
  void advance(const DualAckermannLimits& d,const Vec2& u,double dt,
               const Vec2* measured=nullptr) {
    if (!(dt>0.)) return;
    const bool rolling=measured &&
        (std::abs(measured->x())>.003 || std::abs(measured->y())>.008);
    if (u.x()<.001) {
      if(!rolling) aligning=false;
      return;
    }
    const double h=d.steering_rate*dt;
    Vec2 delta;
    for(int i=0;i<2;++i) {
      const double a=.5*d.axle_distance,b=(2*i-1)*.5*d.track_width;
      delta(i)=std::atan2(a*u.y(),u.x()+b*u.y())-angles(i);
    }
    // Angular error thresholds from dual_ackermann_plant._advance.
    const double error=delta.cwiseAbs().maxCoeff();
    if (measured && error>12.*M_PI/180.) aligning=true;
    if (aligning && rolling) return;
    for(int i=0;i<2;++i) angles(i)+=std::clamp(delta(i),-h,h);
    if(error-h<=2.*M_PI/180.) aligning=false;
  }
  Vec2 reachable(const DualAckermannLimits& d,double dt) const {
    const double K=d.rollingCurvature(),h=d.steering_rate*dt;
    Vec2 band(-K,K);
    for(int i=0;i<2;++i) {
      const double a=.5*d.axle_distance,b=(2*i-1)*.5*d.track_width;
      auto k=[&](double angle) {
        const double t=std::tan(std::clamp(angle,std::atan2(-a*K,1.-b*K),std::atan2(a*K,1.+b*K)));
        return t/(a-b*t);
      };
      band.x()=std::max(band.x(),k(angles[i]-h));
      band.y()=std::min(band.y(),k(angles[i]+h));
    }
    return band;
  }
};

// Measured drive and yaw rates on the two most recent controller ticks.
// The command history still anchors the physical feasibility constraints.
struct WheelFeedback {
  Vec2 now=Vec2::Zero(), prior=Vec2::Zero();
  // Estimated past steering angles from the delayed wheel-feedback
  // integrator. No steering or inhibition flag from the plant is used.
  Vec2 estimated_front=Vec2::Zero();
  bool estimate_valid=false,estimated_held=false;
  // The field bridge clips yaw to the physical rolling curvature before
  // executing it. The QP's wider planning cone is not a wheel measurement.
  double rolling_curvature=0.;
  static Vec2 steeringInput(const Vec2& requested,double curvature) {
    if (!(curvature>0.)) return requested;
    if (requested.x()<.001) return Vec2::Zero();
    const double bound=curvature*requested.x();
    return Vec2(requested.x(),std::clamp(requested.y(),-bound,bound));
  }
};
struct MotionKernel {
  Vec2 current,previous,second,constant;
  Vec2 response=Vec2::Zero(),lo=Vec2::Zero(),hi=Vec2::Zero();
  MotionKernel(int k,double dt,const NRMPParams& params,const Vec2& last,
               const WheelFeedback* feedback) {
    const Vec2 d=(params.lag_s/dt).cwiseMin(1.);
    current=Vec2::Ones()-d;
    previous=k ? d : Vec2::Zero();
    second.setZero();
    constant=k ? Vec2::Zero() : Vec2(d.cwiseProduct(last));
    if (params.inertia_blend.maxCoeff()>0.) {
      // Overlay a causal finite impulse response with a unit static gain
      // on the transport model. Body feedback is known data. Its trend is
      // carried only through the first two prediction intervals.
      const Vec2 alpha=params.inertia_blend;
      const Vec2 y=feedback ? feedback->now : last;
      const Vec2 change=feedback ? Vec2(y-feedback->prior) : Vec2::Zero();
      Vec2 c,h,j=Vec2::Zero(),b=Vec2::Zero();
      if (k==0) {
        c=Vec2(.11,.08);
        h.setZero();
        b=(Vec2::Ones()-c).cwiseProduct(y)+Vec2(.52,.44).cwiseProduct(change);
      } else if (k==1) {
        c=Vec2(.17,.04);
        h=Vec2(.43,.52);
        b=(Vec2::Ones()-c-h).cwiseProduct(y)+Vec2(.37,.36).cwiseProduct(change);
      } else {
        c=Vec2(.21,.05);
        h=Vec2(.55,.47);
        j=Vec2::Ones()-c-h;
      }
      // Linear extrapolation of measured motion has no reverse extension.
      b.x()=std::max(0.,b.x());
      current+=alpha.cwiseProduct(c-current);
      previous+=alpha.cwiseProduct(h-previous);
      second=alpha.cwiseProduct(j);
      constant+=alpha.cwiseProduct(b-constant);
      return;
    }
    if (!params.feedback_dynamics) return;
    const Vec2 now=feedback ? feedback->now : last;
    const Vec2 prior=feedback ? feedback->prior : last;
    // Causal prediction of mean body motion over each 150 ms solve step.
    // Each channel has unit DC gain, including the initial state response.
    if (k==0) {
      current=Vec2(.22,.075);
      constant=Vec2(1.38,1.32).cwiseProduct(now)
              -Vec2(.45,.43).cwiseProduct(prior)
              +Vec2(-.15,.035).cwiseProduct(last);
    } else if (k==1) {
      current=Vec2(.24,.035);
      previous=Vec2(.46,.55);
      constant=Vec2(1.62,1.30).cwiseProduct(now)
              -Vec2(.94,.70).cwiseProduct(prior)
              -Vec2(.38,.185).cwiseProduct(last);
    } else {
      current=Vec2(.25,.04);
      previous=Vec2(.50,.37);
      second=Vec2(.25,.59);
    }
  }
  // Mean wheel velocity attainable over each model interval from the
  // current wheel measurements. Integrate the extreme finite-jerk responses
  // with acceleration saturation. Only the body-motion model uses this
  // projection: no reference, control bound or output command is changed.
  void responseModel(int k,const Robot& r,const NRMPParams& p,
                     const WheelFeedback* wheel,double sample_dt) {
    if(!wheel || !(sample_dt>0.) || p.response_weight.maxCoeff()<=0. ||
       r.kinematics!=Kinematics::DualAckermann) return;
    response=p.response_weight;
    constexpr int N=6;
    for(int axis=0;axis<2;++axis) {
      const double max_a=r.acce_bound[axis]/r.dt;
      const double max_j=axis==0?r.dual.linear_jerk:r.dual.angular_jerk;
      const double vmax=r.max_speed[axis],vmin=axis==0?0.:-vmax;
      const double v=wheel->now[axis];
      const double a=std::clamp((v-wheel->prior[axis])/sample_dt,-max_a,max_a);
      for(int sign:{-1,1}) {
        const double end=(max_a-sign*a)/max_j;
        double sum=0.;
        for(int j=0;j<N;++j) {
          const double t=(k+(j+.5)/N)*r.dt, h=std::min(end,t);
          const double y=v+a*h+sign*(.5*max_j*h*h+max_a*(t-h));
          sum+=std::clamp(y,vmin,vmax);
        }
        (sign>0?hi:lo)[axis]=sum/N;
      }
    }
  }
  void linearizeResponse(const Mat2X& u,int k) {
    if(response.maxCoeff()<=0.)return;
    const Vec2 nom=transport(u,k);
    for(int j=0;j<2;++j) {
      if(nom[j]>=lo[j] && nom[j]<=hi[j])continue;
      const double gain=1.-response[j];
      current[j]*=gain;previous[j]*=gain;second[j]*=gain;
      constant[j]=gain*constant[j]+response[j]*std::clamp(nom[j],lo[j],hi[j]);
    }
    response.setZero();
  }
  Vec2 motion(const Mat2X& u,int k)const {
    Vec2 y=transport(u,k);
    if(response.maxCoeff()>0.)y+=response.cwiseProduct(y.cwiseMax(lo).cwiseMin(hi)-y);
    return y;
  }
  Vec2 transport(const Mat2X& u,int k)const {
    Vec2 value=current.cwiseProduct(u.col(k))+constant;
    if (k>0) value+=previous.cwiseProduct(u.col(k-1));
    if (k>1) value+=second.cwiseProduct(u.col(k-2));
    return value;
  }
};

// Simulation of mean body rates on the prediction grid. This is purely
// a function of past wheel measurements and candidate controls, with no
// access to the route, obstacles, sensor labels or applied action output.
struct RateForecast {
  Vec2 y=Vec2::Zero(),a=Vec2::Zero();
  bool enabled=false;
  RateForecast(const Robot& r,const NRMPParams& p,const WheelFeedback* w,double sample,
               bool separate=false) {
    enabled=w && r.kinematics==Kinematics::DualAckermann && sample>0. &&
            (p.rate_rollout.maxCoeff()>0. || (separate && (p.response_cost>0. || p.planar_response>0.)));
    if (!enabled) return;
    y=w->now;
    const Vec2 limit=r.acce_bound/r.dt;
    a=((y-w->prior)/sample).cwiseMin(limit).cwiseMax(-limit);
  }
  Vec2 mean(const Robot& r,const NRMPParams& p,const Vec2& old,const Vec2& next) {
    constexpr int substeps=10;
    const double h=r.dt/substeps;
    const double clock=next.x()>old.x()?p.rate_delays.x():p.rate_delays.y();
    const Vec2 J(r.dual.linear_jerk,r.dual.angular_jerk);
    const Vec2 A=r.acce_bound/r.dt;
    Vec2 sum=Vec2::Zero();
    for (int i=0;i<substeps;++i) {
      const double t=(i+.5)*h;
      const Vec2& turn=t<p.rate_delays.z()?old:next;
      const double v=std::max(0.,t<clock?old.x():next.x());
      const double curvature=turn.x()>=.001?turn.y()/turn.x():0.;
      Vec2 goal(v,v*curvature);
      const double orbit=r.dual.wheelOrbitRadius();
      const double norm=goal.x()+orbit*std::abs(goal.y());
      if (norm>r.dual.wheel_speed_limit) goal*=r.dual.wheel_speed_limit/norm;
      for (int j=0;j<2;++j) {
        // Invert the stopping area of the linear acceleration ramp.
        // Changes of acceleration are bounded at each integration step.
        const double e=goal[j]-y[j],q=h*J[j];
        const double desired=std::copysign(std::min(A[j],
            std::sqrt(2.*J[j]*std::abs(e)+.25*q*q)-.5*q),e);
        a[j]+=std::clamp(desired-a[j],-q,q);
        const double z=y[j]+h*a[j];
        const double cap=std::clamp(z,j?-r.max_speed[j]:0.,r.max_speed[j]);
        if (cap!=z) a[j]=0.;
        y[j]=cap;
      }
      if (y.x()<.001) y.y()=a.y()=0.;
      const double bound=y.x()+orbit*std::abs(y.y());
      if(bound>r.dual.wheel_speed_limit) y*=r.dual.wheel_speed_limit/bound;
      sum+=y;
    }
    return sum/substeps;
  }
  Vec2 mix(const Robot& r,const NRMPParams& p,const Vec2& old,const Vec2& next,
           const Vec2& transport) {
    if(!enabled) return transport;
    return transport+p.rate_rollout.cwiseProduct(mean(r,p,old,next)-transport);
  }
};

// Port of neupan/blocks/nrmp.py with the cvxpy problem restated as a QP for
// OSQP. The neg()-penalty cost 0.5*ro_obs*||neg(I)||^2 is reformulated with
// slack variables e >= max(0, -I), which is exact at the optimum.
//
// Base variables are [ s (3*(T+1)) | u (2*T) | d (T) | e (max_num*T) ].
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

  // fa_list: T of (max_num, 2), optionally with a third yaw column for
  // a tight turn; fb_list: T of (max_num,). Pass empty lists
  // for the no-point case (equivalent to zero fa/fb upstream).
  // Gauss-Newton model in the displacement from the current state iterate.
  struct DensityCost {
    double cost=0.;
    Vec2 gradient=Vec2::Zero();
    Mat22 hessian=Mat22::Zero();
    Vec3 axis_grad=Vec3::Zero();
    Mat33 axis_hess=Mat33::Zero();
    double poseValue(const Vec3& step)const {
      return value(step.head<2>())+step.dot(axis_grad+.5*axis_hess*step);
    }
    double value(const Vec2& step)const {
      return cost+step.dot(gradient+.5*hessian*step);
    }
  };
  using Density=std::vector<DensityCost>;
  Result solve(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
               const Vec& ref_us, const std::vector<Mat>& fa_list,
               const std::vector<Vec>& fb_list,
               const Vec2* applied_command = nullptr, double command_dt = 0.0,
               const Vec2* applied_acceleration = nullptr,
               const WheelFeedback* feedback = nullptr,const Density* density=nullptr);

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
  void setExtentMass(double x) { p_.extent_mass=std::clamp(x,0.,1.); }
  // Called once per control tick. No center before the first accepted
  // QP, or after a reset. Unchanged over the entire PAN iteration.
  const Mat2X* shiftPrevious(const Mat2X* previous,double tick) {
    if(previous && p_.proximal>0.) {
      if(previous->cols()!=T_ || !previous->allFinite())
        throw std::invalid_argument("invalid prior primal solution");
      center_=NRMPParams::shiftPrimal(*previous,tick,robot_.dt);
      return &center_;
    }
    center_.resize(2,0);
    return nullptr;
  }
  double drivePenalty() const {return drive_penalty_;}
  const Vec2& steeringAngles()const {return steering_.angles;}
  const Vec2& observedBand()const {return observed_band_;}
  bool steeringAligning()const {return steering_.aligning;}
  bool steeringSynced()const {return steering_synced_;}
  bool rollingSynced()const {return rolling_synced_;}
  Vec2 observeCommand(const Vec2* last,double dt,const WheelFeedback* feedback=nullptr) {
    // The tick observer anticipates the next steering boundary. A
    // single large command difference can otherwise leave its angles
    // frozen forever while the delayed drive has already resumed. Only
    // sustained disagreement beyond the transport interval invalidates
    // this hypothesis. Synchronize the soft cost's internal memory with
    // the delayed estimate, then propagate the latest issued command.
    steering_synced_=rolling_synced_=false;
    const Vec2 issued=last ? WheelFeedback::steeringInput(*last,feedback ? feedback->rolling_curvature : 0.) :
                              Vec2::Zero().eval();
    // Opposing wheel estimates can also leave the rolling curvature
    // intersection empty. Never replace them with an equally impossible
    // pair, or with an estimate still predicting a drive interruption.
    bool inconsistent=false,driving_turn=false;
    std::optional<Vec2> rolling;
    if (p_.alignment_sync_s>0. && p_.alignment_memory && last && dt>0. &&
        feedback && feedback->estimate_valid &&
        feedback->now.x()>.003 && feedback->estimated_front.allFinite()) {
      const Vec2 current=steering_.reachable(robot_.dual,dt);
      const bool empty=current.x()>current.y();
      if (!feedback->estimated_held && (steering_.aligning || empty)) {
        const SteeringMemory delayed{feedback->estimated_front};
        const Vec2 candidate=delayed.reachable(robot_.dual,dt);
        inconsistent=candidate.x()<=candidate.y() &&
            delayed.angles.cwiseAbs().maxCoeff()<=robot_.dual.steering_limit;
      }
      // Both observers can latch while the body keeps rolling. Recover
      // from a physically empty intersection using stable measured twists.
      // For a non-empty band on the field bridge, require additional proof:
      // drive is not decelerating and BOTH inferred angles already match
      // the requested turn. A coast to a stop must not count as alignment.
      if (steering_.aligning && feedback->estimated_held) {
        const double tolerance=std::min(2.*M_PI/180.,dt*robot_.dual.steering_rate);
        // During a rolling restart the speed and yaw channels have different
        // delays. Their ratio need not yet be a settled steering measurement.
        // Sustained forward acceleration into the requested turn contradicts
        // a simulated brake-for-steering hold. Only release the observer's
        // latch: advance() still enforces the normal servo slew and can
        // immediately re-latch on a large change of target.
        driving_turn=feedback->rolling_curvature>0. && !empty &&
            feedback->now.x()>=.05 && feedback->prior.x()>=0. &&
            feedback->now.x()-feedback->prior.x()>.005 &&
            issued.x()>=.05 && issued.y()*feedback->now.y()>0. &&
            std::abs(feedback->now.y())>.008 &&
            std::abs(feedback->now.y())<=feedback->rolling_curvature*feedback->now.x()+1.e-9;
        const bool follows=feedback->rolling_curvature>0. && feedback->now.x()>=feedback->prior.x() &&
            FeedbackAngles::rollingEstimate(feedback->now,issued,tolerance,robot_.dual).has_value();
        if (empty || follows)
          rolling=FeedbackAngles::rollingEstimate(feedback->now,feedback->prior,tolerance,robot_.dual);
      }
    }
    disagreement_s_=inconsistent ? disagreement_s_+dt : 0.;
    rolling_s_=rolling ? rolling_s_+dt : 0.;
    driving_turn_s_=driving_turn ? driving_turn_s_+dt : 0.;
    const double dwell=std::max(p_.alignment_sync_s,p_.rate_delays.z());
    const bool resume_slew=driving_turn && driving_turn_s_+1.e-9>=dwell;
    if ((inconsistent && disagreement_s_+1.e-9>=dwell) || (rolling && rolling_s_+1.e-9>=dwell)) {
      steering_.angles=rolling ? *rolling : feedback->estimated_front;
      steering_.aligning=false;
      steering_synced_=true;
      rolling_synced_=rolling.has_value();
      disagreement_s_=rolling_s_=driving_turn_s_=0.;
    } else if (resume_slew) {
      steering_.aligning=false;
      driving_turn_s_=0.;
    }
    if (p_.steering_memory && last) {
      steering_.advance(robot_.dual,issued,dt,p_.alignment_memory && feedback ? &feedback->now:nullptr);
      if (resume_slew && !steering_.aligning) steering_synced_=rolling_synced_=true;
    }
    // Steering can realign while the drive is held at rest. Requiring a
    // rolling change in one tick makes zero the only cheap command when
    // departure needs the opposite curvature. Include the available
    // alignment interval in the soft first-step cost. The actual slew,
    // cone, jerk, delay and velocity constraints remain unchanged.
    alignment_time_=0.;
    drive_penalty_=0.;
    // Charge drive effort that builds up during a pending angle change.
    // Its gain is proportional to unresolved drive demand relative to
    // the acceleration budget. This is a soft cost on u[0], never a
    // replacement of the optimized command or an interlock.
    if (p_.alignment_effort>0. && feedback && last && dt>0. && steering_.aligning) {
      const double dv=std::max(0.,last->x()-feedback->now.x());
      const double q=dt*robot_.acce_bound.x()/robot_.dt;
      drive_penalty_=p_.alignment_effort*dv*dv/(q*q+dv*dv);
    }
    if (p_.alignment_preview>0. && feedback && last && dt>0.) {
      const auto speed=[&](const Vec2& u) {
        return std::abs(u.x())+robot_.dual.wheelOrbitRadius()*std::abs(u.y());
      };
      // The time a rolling wheel would require to unwind grows
      // with the observed steering angle. Account for this continuously.
      const double fraction=std::min(1.,steering_.angles.cwiseAbs().maxCoeff()/
                                             robot_.dual.rolling_steering_limit);
      const double scale=p_.alignment_scale+p_.alignment_angle*fraction*fraction;
      const double resolution=scale*robot_.dual.command_linear_jerk*dt*dt;
      const double m=std::max(speed(*last),speed(feedback->now));
      const double x=std::clamp(1.-m/resolution,0.,1.);
      alignment_time_=p_.alignment_preview*x*x*(3.-2.*x);
    }
    p_.alignment_fraction=p_.alignment_preview>0.?alignment_time_/p_.alignment_preview:0.;
    observed_band_=steeringBand(last,dt);
    return observed_band_;
  }
  bool jerkBoundaryRecovery() const { return jerk_boundary_recovery_; }

  // Objective in the original cvxpy form, evaluated at a given solution.
  double objective(const Mat3X& s, const Mat2X& u, const Vec& d,
                   const Mat3X& nom_s, const Mat3X& ref_s, const Vec& ref_us,
                   const std::vector<Mat>& fa_list,
                   const std::vector<Vec>& fb_list,
                   const Vec2* applied_command = nullptr, double command_dt = 0.,
                   const Vec2* applied_acceleration = nullptr,const Density* density=nullptr) const;

 private:
  void resizeProblem();
  Vec2 steeringBand(const Vec2* before,double dt) const;
  void assemble(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
                const Vec& ref_us, const std::vector<Mat>& fa_list,
                const std::vector<Vec>& fb_list,
                const Vec2* applied_command, double command_dt,
                const Vec2* applied_acceleration, const WheelFeedback* feedback,const Density* density);

  Robot robot_;
  NRMPParams p_;
  SteeringMemory steering_;
  Vec2 observed_band_=Vec2::Zero();
  bool steering_synced_=false,rolling_synced_=false;
  double alignment_time_=0.,drive_penalty_=0.,disagreement_s_=0.,rolling_s_=0.,driving_turn_s_=0.;
  Mat2X center_;
  int T_, M_, nz_, nc_;
  int off_u_, off_d_, off_e_;
  int off_a_[2]={-1,-1};

  Eigen::SparseMatrix<double> P_, A_;
  Vec q_, lb_, ub_;

  std::unique_ptr<OsqpEigen::Solver> solver_;
  bool initialized_ = false;

  double steeringSlew() const { return robot_.kinematics==Kinematics::DualAckermann ? p_.turn_slew_weight : 0.; }
  static constexpr bool dual_spin_ = false;
  bool jerk_boundary_recovery_ = false;
};

}  // namespace neupan
