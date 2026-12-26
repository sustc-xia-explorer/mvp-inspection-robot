// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "neupan/nrmp.hpp"
#include "neupan/dynamic_prediction.hpp"
#include <algorithm>

namespace neupan {
// Support of an observed circular arc under translation uncertainty.
// Closest feature of a rectangle supplies a signed-distance subgradient.
// No path coordinate or reference velocity enters this computation.
class SurfaceCost {
  struct Disc {Vec2 center; double radius;};
  const Robot& robot;
  Vec2 half;
  std::vector<std::vector<Disc>> samples;
  std::vector<std::vector<Disc>> axial;
  struct Flow { Vec2 center,velocity; double radius; };
  std::vector<std::vector<Flow>> moving;
  struct Return { Vec2 location, velocity; double planar=0.; };
  std::vector<Return> measured;
  // A translated support with uncertain measurement-to-actuation time
  // sweeps a segment. Project onto the segment interior or an end cap.
  struct SweptDisc {
    Vec2 center; double radius;
    Vec2 extent;
    double uncertainty=0.,mass=1.;
    Vec2 residual(const Vec2& pose) const {
      const Vec2 v=pose-center;
      const double n=extent.squaredNorm();
      if(n<1.e-12)return v;
      return v-std::clamp(v.dot(extent)/n,-1.,1.)*extent;
    }
  };
  std::vector<std::vector<SweptDisc>> occupancy;
  std::vector<std::vector<SweptDisc>> slowing;
  std::vector<std::vector<SweptDisc>> exposure;
  std::vector<std::vector<SweptDisc>> distribution,broad;
  // Exclusive range ends for hypotheses of the same observed surface.
  std::vector<std::vector<size_t>> ends;
  struct Lag {Vec2 center; double gain;};
  std::vector<Lag> lag;
  double age=0.,launch_mass=1.,planar_energy=0.;
  bool planar_visible=false;
  static Mat22 rotation(double yaw) {
    double c=std::cos(yaw),s=std::sin(yaw);
    Mat22 R;R<<c,-s,s,c;
    return R;
  }
  double gap(Vec2 d,Vec2* normal=nullptr)const {
    const Vec2 dq=d.cwiseAbs()-half;
    const Vec2 exterior=dq.cwiseMax(0.);
    const double m=exterior.norm();
    if (normal) {
      Vec2 n=m>1.e-9 ? Vec2(exterior/m) :
              (dq.x()>=dq.y() ? Vec2(1,0) : Vec2(0,1));
      *normal=Vec2(std::copysign(n.x(),-d.x()),std::copysign(n.y(),-d.y()));
    }
    return m+std::min(0.,dq.maxCoeff());
  }
 public:
  // Half the expected squared penetration under a uniform displacement
  // along the separating normal in [-a,a]. The subproblem uses its
  // gradient and nonnegative curvature in signed-distance coordinates.
  static Vec3 normalLoss(double x,double a) {
    if(x<=-a) return Vec3::Zero();
    if(x>=a) return Vec3(.5*(x*x+a*a/3.),x,1.);
    const double y=x+a,w=.5*y/a;
    return Vec3((w/6.)*y*y,(.5*w)*y,w);
  }
  // A falling velocity component along the recent mean is evidence
  // that an extrapolation through the intersection need not persist.
  // Supplement the normal hypotheses with the integral of a velocity
  // relaxing towards the opposite of that mean. Resolution is the same
  // speed used to identify motion in the tracker. The weight and its
  // first derivative vanish at the noise floor. No ego pose is used.
  static double reversalMass(const Vec2& v,const Vec2& trend,double resolution) {
    const Vec2 mean=v-trend;
    const double drop=-trend.dot(mean)/std::hypot(mean.norm(),resolution);
    const double z=std::max(0.,drop-resolution);
    return z*z/(z*z+resolution*resolution);
  }
  static Vec2 reversalMotion(const Vec2& v,const Vec2& trend,double t,double tau) {
    const double h=-tau*std::expm1(-t/tau);
    return h*v+(h-t)*(v-trend);
  }
  // Confidence that speed is just emerging from the resolution band.
  // The slower side of the band is below reliable velocity resolution.
  // Above the band, the original velocity and acceleration forecasts
  // already have a fully resolved speed. Only the extra hypothesis fades.
  static double onsetMass(double speed,double resolution,double width) {
    if(!(width>0.))return 1.;
    const auto smooth=[](double x) {
      x=std::clamp(x,0.,1.);
      return x*x*(3.-2.*x);
    };
    const double x=(speed-resolution)/width;
    return smooth(4.*x)*smooth(2.*(1.-x));
  }
  // Near motion onset the estimated velocity still averages earlier
  // quiet returns. Use the observed rise above the recent mean to bound
  // an additional leading velocity, limited by the tracker's speed range.
  // No variance is removed from either the central or the outer samples.
  static double onsetGrowth(const Vec2& v,const Vec2& trend,double resolution,
                            double limit,double gain) {
    const double speed=v.norm();
    if(!(speed>resolution && speed<limit && gain>0.))return 0.;
    const double old=(v-trend).norm();
    if(old>=resolution)return 0.;
    return std::min(limit-speed,gain*v.dot(trend)/speed);
  }
  // When two projected envelopes converge faster than sensor motion
  // resolution, a late arrival may lose the space between them. Combine
  // the free width at closest approach with each inward speed. Interpolate
  // continuously between the protected minor width and diagonal. This
  // confidence only scales the extra timing cost; every individual
  // occupancy term and all separation rows remain as before.
  static double convergence(const Vec2& delta,const Vec2& va,const Vec2& vb,
                            double radii,const Vec2& half,double margin,
                            double horizon,double resolution) {
    const Vec2 diff=va-vb;
    const double speed=diff.squaredNorm(),distance=delta.norm();
    if(distance<1.e-8 || speed<1.e-12)return 0.;
    const double inward=std::min(va.dot(delta),-vb.dot(delta))/distance;
    if(inward<=resolution)return 0.;
    auto smooth=[](double x){x=std::clamp(x,0.,1.);return x*x*(3.-2.*x);};
    const double t=std::clamp(diff.dot(delta)/speed,0.,horizon);
    const double gap=(delta-t*diff).norm()-radii-2.*margin;
    const double width=(2.*half.norm()-gap)/(2.*(half.norm()-half.minCoeff()));
    return smooth(width)*smooth((inward-resolution)/resolution);
  }
  // Estimate world-frame angular velocity from the exponential mean
  // flow (time constant .56 s). Under constant rotation, the difference
  // v-mean equals .56*omega*J*mean. Regularization makes velocity at
  // rest well-defined and attenuates orientation noise at low speed.
  static Vec2 flowTurning(const Vec2& v,const Vec2& trend,double t,
                          double linear_gain,double mix) {
    const Vec2 previous=v-trend,normal(-v.y(),v.x());
    const double cross=normal.dot(trend);
    const double noise=.12*.12;
    const double omega=cross/(.56*(previous.squaredNorm()+noise));
    const double phi=.5*omega*t;
    const double sinc=std::abs(phi)<1.e-7 ? 1.-phi*phi/6.:std::sin(phi)/phi;
    const Vec2 arc=t*((sinc*std::cos(phi)-1.)*v+(sinc*std::sin(phi))*normal);
    // Replace only the orthogonal component of the trend forecast.
    // The first constant-velocity hypothesis remains unchanged.
    const Vec2 lateral=(linear_gain*cross/(v.squaredNorm()+noise))*normal;
    return linear_gain*trend+mix*(arc-lateral);
  }

  // Relative occluded area that cannot be covered by a single
  // protected body footprint. An arc too small to contribute excess
  // area retains its full original collision loss and all its rows.
  // Radial compact support is tied to the horizon and body dimensions,
  // without reference coordinates, scene labels or velocity commands.
  static double extentMass(const Robot& robot,const Vec2& pose,const NRMPParams& p,
        const std::vector<DynamicPrediction::Surface>* observed,
        const std::vector<DynamicPrediction::OccludedArc>* lost) {
    const Vec2 half=robot.vertices.cwiseAbs().rowwise().maxCoeff();
    const double cover=half.norm()+p.contact_margin;
    const double reach=robot.dt*robot.T*robot.max_speed.x();
    auto smooth=[](double u) {u=std::clamp(u,0.,1.);return u*u*(3.-2.*u);};
    double weight=0.;
    auto accumulate=[&](const auto& disc) {
      const double a=disc.radius*disc.radius-cover*cover;
      const double size=smooth(a/(4.*half.squaredNorm()));
      const double gap=(disc.center-pose).norm()-disc.radius;
      const double mass=size*smooth(1.+(reach-gap)/(4.*half.norm()));
      weight+=mass*(1.-weight);
    };
    if(observed)for(const auto& d:*observed)accumulate(d);
    if(lost)for(const auto& d:*lost)accumulate(d);
    return weight;
  }
  SurfaceCost(const Robot& r,const std::vector<DynamicPrediction::Surface>* visible,
              const std::vector<DynamicPrediction::OccludedArc>* lost,double frame_age,double band,
              double flow_sigma,double track_sigma,double velocity_sigma,double radius_sigma,double initial_sigma=0.,
              const NRMPParams* weights=nullptr,double scale=0.,
              const Vec3* observer=nullptr,double drive=0.)
      : robot(r),half(r.vertices.cwiseAbs().rowwise().maxCoeff()),samples(r.T),axial(r.T),moving(r.T),occupancy(r.T),slowing(r.T),exposure(r.T),distribution(r.T),broad(r.T),ends(r.T) {
    // Fuse the relative fit-error model with a finite spatial
    // uncertainty scale. Only the added margin saturates, never the
    // observed radius itself. No object classes or radius thresholds.
    auto fit=[&](double radius){
      return radius*radius_sigma*(scale>0.?scale/std::hypot(scale,radius):1.);
    };
    std::vector<Flow> joint;
    std::vector<double> confidence;
    if(weights && weights->exposure_pair>0.) {
      if(visible)for(const auto& a:*visible)joint.push_back({a.center,a.velocity,a.radius});
      if(lost)for(const auto& a:*lost)joint.push_back({a.center,a.velocity,a.radius});
      confidence.assign(joint.size(),0.);
      for(size_t j=0;j<joint.size();++j)for(size_t i=0;i<j;++i) {
        const auto& a=joint[i];const auto& b=joint[j];
        const double q=convergence(b.center-a.center,a.velocity,b.velocity,a.radius+b.radius,
            half,weights->contact_margin,r.T*r.dt+frame_age,weights->reversal_resolution);
        for(size_t k:{i,j})confidence[k]+=q*(1.-confidence[k]);
      }
    }
    for (int t=0;t<r.T;++t) {
      size_t arc_id=0;
      const double time=(t+1)*r.dt+frame_age;
      auto add=[&](Vec2 c,Vec2 v,double radius,Vec2 growth,double motion,double noise=0.){
        const double paired=confidence.empty()?1.:1.-weights->exposure_pair*(1.-confidence[arc_id++]);
        if (weights && weights->flow_heading>0. && v.squaredNorm()>0.)
          moving[t].push_back({c+time*v,v,radius});
        // Uncertainty in the time of reaching a future pose.
        // If the finite-response base is late, an approaching track
        // may already be further along its predicted path. Sweep only
        // forward from that time. Use compact physical support and a
        // smooth speed weight so stationary returns contribute zero.
        if (weights && weights->exposure_cost>0. && paired>0. && v.squaredNorm()>0.) {
          const double tau=std::min(time,weights->exposure_s);
          const Vec2 span=.5*tau*v;
          const double v2=v.squaredNorm(),s2=robot.max_speed.x()*robot.max_speed.x();
          exposure[t].push_back({c+time*v+span,radius,span,0.,paired*v2/(v2+.25*s2)});
        }
        if (weights && weights->axial_density>0.)
          axial[t].push_back({c+time*v,radius});
        // Large surfaces require longer travel to pass the tangent.
        // Add a smoothly vanishing spatial loss on the nominal centre,
        // scaled by the measured extent. This does not modify any
        // separation margin, prediction knot, or reference state.
        if (weights && weights->broad_density>0.) {
          const double size=radius*(1.+weights->broad_scale);
          broad[t].push_back({c+time*v,size,Vec2::Zero()});
        }
        if (weights && weights->motion_density>0.) {
          // Two equally weighted motion priors: constant velocity and
          // integrated exponential decay. Isotropic diffusion represents
          // future motion errors, also when current velocity is zero.
          const double tau=weights->motion_tau;
          const double h=-tau*std::expm1(-time/tau);
          const double extent=radius+weights->motion_spread*std::sqrt(time);
          distribution[t].push_back({c+h*v,extent,Vec2::Zero()});
          distribution[t].push_back({c+time*v,extent,Vec2::Zero()});
        }
        // Bounded uncertainty grows with projected travel, including age.
        radius+=fit(radius)+motion*track_sigma+flow_sigma*std::min(1.,time*v.norm())+noise;
        samples[t].push_back({c+time*v,radius});
        if (v.squaredNorm()>1.e-5) {
          const double h=std::min(time,band);
          samples[t].push_back({c+(time-h)*v,radius});
          samples[t].push_back({c+(time+h)*v+time*growth,radius});
        }
      };
      if (visible) for (const auto& a:*visible) {
        // Model variance of a track decays as repeated observations
        // support a static surface. No encounter or route classification.
        const double motion=a.moved ? std::exp(-a.quiet_time/2.) : 0.;
        // Until velocity is observable, a new arc is a distribution of
        // possible translations. Spatial variance contracts with repeated
        // world-frame correspondences and is isotropic in the sensor plane.
        double prior_sigma=initial_sigma;
        if(weights && weights->closing_sigma>0. && observer && drive>0.) {
          const Vec2 delta=rotation(observer->z()).transpose()*(a.center-observer->head<2>());
          prior_sigma=weights->approachingNoise(delta,half,a.radius,drive,initial_sigma);
        }
        if(weights && weights->frontal_sigma>0. && observer && drive>0. && half.y()>0.) {
          const Vec2 delta=rotation(observer->z()).transpose()*(a.center-observer->head<2>());
          if(delta.x()>0.) {
            const double w=NRMPParams::coverMass(delta.y(),a.radius,half.y());
            prior_sigma=std::hypot(prior_sigma,weights->frontal_sigma*w*drive);
          }
        }
        const double sigma=weights?weights->arcNoise(a.radius,half,prior_sigma):prior_sigma;
        const double noise=sigma*std::min(time,1.6)*std::exp(-a.observation_span/.235);
        add(a.center,a.velocity,a.radius,a.growth,motion,noise);
        if(weights && weights->onset_boost>0. && a.moved) {
          const double speed=onsetMass(a.velocity.norm(),weights->reversal_resolution,weights->onset_band)*
                              onsetGrowth(a.velocity,a.trend,weights->reversal_resolution,
                                         weights->flow_speed_limit,weights->onset_boost);
          if(speed>a.growth.norm()) {
            const Vec2 leading=a.center+(time+std::min(time,band))*a.velocity+
                               time*speed*a.velocity.normalized();
            samples[t].push_back({leading,samples[t].back().radius});
          }
        }
        if (weights && weights->contact_cost>0.) {
          // The physical occupied region is separate from the uncertainty
          // envelope used by the original separation constraints. Compare
          // constant velocity to an extrapolation of its observed trend.
          // The latter relaxes to a bounded displacement for long horizons.
          const double h=1.25*(-std::expm1(-time/1.25));
          const Vec2 c=a.center+time*a.velocity;
          const Vec2 change=weights->flow_turn_mix>0.
              ? flowTurning(a.velocity,a.trend,time,weights->trend_gain*h,weights->flow_turn_mix)
              : Vec2(weights->trend_gain*h*a.trend);
          // Time variation is symmetric about both estimates and scales
          // with observed motion. No path or command enters this support.
          const Vec2 extent=std::min(time,weights->contact_band)*a.velocity;
          // The variance of displacement grows linearly with time.
          // Tracks with consistent stationary history reduce uncertainty.
          const double prior=std::exp(-a.observation_span/.235);
          const double error=weights->contact_diffusion*
              std::sqrt(time*(motion+(1.-motion)*prior));
          occupancy[t].push_back({c,a.radius,extent,error});
          occupancy[t].push_back({c+change,a.radius,extent,error});
          if(weights->reversal_cost>0. && a.moved) {
            const double mass=reversalMass(a.velocity,a.trend,weights->reversal_resolution);
            if(mass>0.) {
              const Vec2 m=reversalMotion(a.velocity,a.trend,time,weights->reversal_tau);
              slowing[t].push_back({a.center+m,a.radius,Vec2::Zero(),error,mass});
            }
          }
        }
        // Propagate observed velocity variation through the time horizon.
        // The uncertainty set is centred on constant velocity and sampled
        // in both directions, independent of the ego reference or controls.
        if (velocity_sigma>0. && a.innovation.squaredNorm()>1.e-4) {
          const Vec2 center=a.center+time*a.velocity;
          const double r=(scale>0.?a.radius+fit(a.radius):a.radius*(1.+radius_sigma))+
                         motion*track_sigma+noise;
          const Vec2 dx=velocity_sigma*std::min(time,1.6)*a.innovation;
          for (double u:{-.5,.5,-1.,1.}) samples[t].push_back({center+u*dx,r});
        }
        if (weights && weights->reduce_hypotheses) ends[t].push_back(samples[t].size());
      }
      if (lost) for (const auto& a:*lost) {
        add(a.center,a.velocity,a.radius,Vec2::Zero(),1.);
        if (weights && weights->reduce_hypotheses) ends[t].push_back(samples[t].size());
        if (weights && weights->contact_cost>0.)
          occupancy[t].push_back({a.center+time*a.velocity,a.radius,
              std::min(time,weights->contact_band)*a.velocity,weights->contact_diffusion*std::sqrt(time)});
      }
    }
  }
  // At low measured speed a steering error is difficult to infer
  // from yaw rate. Emphasize the full footprint at reliable slow
  // returns in the speed range traversable within one response time.
  // A compact kernel has zero slope at both the cutoff and the origin.
  static double slowMass(double speed2,double scale) {
    if(!(scale>0.))return 0.;
    const double z=std::max(0.,1.-speed2/(scale*scale));
    return z*z;
  }
  // A second realization of body motion at each occupancy time. The
  // average of an exponentially decaying actuator error mixes the nominal
  // displacement with integrated constant measured body velocity. Derive
  // the latter by integrating the body twist, including measured rotation.
  // Only the cost sees this uncertainty, not the nominal plant or outputs.
  void sampleInertia(const Vec3& start,const Vec2& feedback,const NRMPParams& p) {
    launch_mass=p.scan_launch_s>0.?slowMass(feedback.x()*feedback.x()+
        half.squaredNorm()*feedback.y()*feedback.y(),p.scan_launch_s*robot.acce_bound.x()/robot.dt):1.;
    // Wheel motion already in progress affects the remaining distance
    // during a turn even if future commands request the opposite turn.
    planar_energy=std::min(1.,feedback.squaredNorm()>0. ?
      (feedback.x()*feedback.x()+half.squaredNorm()*feedback.y()*feedback.y())/
      (robot.max_speed.x()*robot.max_speed.x()):0.);
    lag.clear();
    if (p.inertia_cost<=0.)return;
    lag.reserve(robot.T);
    for(int k=0;k<robot.T;++k) {
      const double t=(k+1)*robot.dt;
      const double alpha=-p.inertia_fraction*p.inertia_time*std::expm1(-t/p.inertia_time)/t;
      const double theta=.5*t*feedback.y(),heading=start.z()+theta;
      const double distance=t*feedback.x()*(std::abs(theta)<1.e-8?1.:std::sin(theta)/theta);
      const Vec2 center=start.head<2>()+distance*Vec2(std::cos(heading),std::sin(heading));
      lag.push_back({center,1.-alpha});
    }
  }
  // Continuous evidence for an extended, slowly translating edge.
  // For each endpoint seek a chord with supporting returns near its
  // interior. The footprint widths set the scale over which the chord
  // must persist. This estimates the confidence of extra spatial loss
  // only. All isolated points keep their original constraints, terms
  // and their raw proximity test. No environment geometry is provided.
  static double chordMass(const Vec2& chord,const Vec2& mid,const Vec2& half) {
    const double d=chord.norm(),a=half.minCoeff(),b=half.maxCoeff();
    if(d<=2.*a)return 0.;
    const double projection=mid.dot(chord)/(d*d);
    if(projection<=0. || projection>=1.)return 0.;
    const double cross=(mid.x()*chord.y()-mid.y()*chord.x())/d;
    const double length=std::min(1.,(d-2.*a)/(2.*(half.norm()-a)));
    const double width=4.*projection*(1.-projection);
    const double tol=(b+a)*.04;
    return length*length*(3.-2.*length)*width*width*slowMass(cross*cross,tol);
  }
  void estimateEdges(const NRMPParams& p) {
    if(p.planar_cost<=0. || measured.size()<3)return;
    std::vector<double> base;
    for(const auto& q:measured)base.push_back(slowMass(q.velocity.squaredNorm(),p.reversal_resolution));
    for(size_t a=0;a<measured.size();++a)if(base[a]>0.)
      for(size_t b=a+1;b<measured.size();++b)if(base[b]>0.) {
        const Vec2 chord=measured[b].location-measured[a].location;
        const double d2=chord.squaredNorm();
        if(d2<=4.*half.minCoeff()*half.minCoeff() || d2>p.surface_support*p.surface_support)continue;
        double value=0.;
        for(size_t k=0;k<measured.size();++k)if(k!=a && k!=b && base[k]>0.) {
          const Vec2 mid=measured[k].location-measured[a].location;
          value=std::max(value,base[k]*chordMass(chord,mid,half));
        }
        const double weight=value*base[a]*base[b];
        planar_visible=planar_visible || weight>0.;
        for(size_t k:{a,b}) measured[k].planar=std::max(measured[k].planar,weight);
      }
  }
  bool measureResponse(const NRMPParams& p) const {
    return p.response_cost>0. || (p.planar_response>0. && planar_visible && planar_energy>0.);
  }
  // The nearest-distance variable can give the same cost to an
  // isolated return and a cluster of surfaces. Use a second isotropic
  // residual on a spatially thinned copy of the current scan. It has no
  // reference tangent, ego velocity or information about object type.
  void sampleCloud(const Mat2X& cloud,const Mat2X* velocity,double delay,
                   const Vec2& origin,const NRMPParams& p) {
    if (p.surface_density<=0. && p.scan_footprint<=0. && p.planar_cost<=0. && !p.hasContinuation()) return;
    double support=p.scan_footprint>0.?std::max(p.surface_support,half.norm()+p.d_min):p.surface_support;
    if(p.planar_cost>0.)support=std::max(support,half.norm()+p.planar_margin);
    age=delay;
    const double horizon=robot.T*robot.dt+(p.hasContinuation()?p.continuation_time:0.);
    for (int i=0;i<cloud.cols();++i) {
      const Vec2 x=cloud.col(i),v=velocity ? Vec2(velocity->col(i)) : Vec2::Zero();
      const double radius=support+horizon*robot.max_speed.x()+(horizon+age)*v.norm();
      if ((x-origin).squaredNorm()>radius*radius) continue;
      bool covered=false;
      for (const auto& sample:measured) {
        if ((sample.location-x).squaredNorm()<.01 &&
            (sample.velocity-v).squaredNorm()<.01) { covered=true; break; }
      }
      if (!covered) measured.push_back({x,v});
    }
    estimateEdges(p);
  }
  template<bool derivatives=true>
  NRMP::DensityCost integrate(int t,const Vec2& pose,const NRMPParams& p,
                              const Vec2* offset=nullptr)const {
    NRMP::DensityCost term;
    const bool terminal=t==robot.T;
    const double time=terminal ? t*robot.dt+age+p.continuation_time : (t+1)*robot.dt+age;
    const double weight=terminal ? p.continuation_density : p.surface_density;
    for (const auto& z:measured) {
      const Vec2 delta=pose-z.location-time*z.velocity;
      const double d2=delta.squaredNorm();
      if(!terminal && z.planar>0.) {
        const double margin=half.norm()+p.planar_margin;
        // A second sample is displaced by the predicted finite-response
        // error at this knot. Keep the offset fixed in each QP and
        // recompute it in the next linearization. Its weight vanishes
        // at rest and in agreement with the nominal rollout.
        if(offset && p.planar_response>0. && planar_energy>0.) {
          const Vec2 shifted=delta+*offset;
          if(shifted.squaredNorm()<margin*margin) {
            const double d=shifted.norm(),e=margin-d;
            const double r=offset->squaredNorm(),s=p.contact_margin;
            const double w=p.planar_response*planar_energy*z.planar*r/(r+s*s);
            term.cost+=.5*w*e*e;
            if constexpr(derivatives) {
              const Vec2 normal=shifted/std::max(d,1.e-8);
              term.gradient-=w*e*normal;
              term.hessian+=w*(normal*normal.transpose());
            }
          }
        }
        if(d2<margin*margin) {
          const double d=std::sqrt(d2),e=margin-d,w=p.planar_cost*z.planar;
          term.cost+=.5*w*e*e;
          if constexpr (derivatives) {
            const Vec2 normal=delta/std::max(d,1.e-8);
            term.gradient-=w*e*normal;
            term.hessian+=w*(normal*normal.transpose());
          }
        }
      }
      if (d2>=p.surface_support*p.surface_support) continue;
      const double d=std::sqrt(d2);
      const double residual=p.surface_support-d;
      term.cost+=.5*weight*residual*residual;
      if constexpr (derivatives) {
        const Vec2 n=delta/std::max(d,1.e-8);
        term.gradient-=weight*residual*n;
        term.hessian+=weight*(n*n.transpose());
      }
    }
    if (terminal) return term;
    auto residuals=[&](const std::vector<SweptDisc>& discs,double body,double weight,const Vec2& x,double gain) {
      for(const auto& disc:discs) {
        const Vec2 delta=disc.residual(x);
        const double support=body+disc.radius;
        const double width=support+disc.uncertainty;
        if (delta.squaredNorm()>=width*width) continue;
        const double d=delta.norm(),residual=support-d;
        const Vec3 loss=normalLoss(residual,disc.uncertainty);
        const double coeff=disc.mass*weight;
        term.cost+=coeff*loss.x();
        if constexpr (derivatives) {
          const Vec2 n=gain*(delta/std::max(d,1.e-8));
          term.gradient-=coeff*loss.y()*n;
          term.hessian+=coeff*loss.z()*(n*n.transpose());
        }
      }
    };
    if (!occupancy[t].empty()) {
      const double support=half.norm()+p.contact_margin;
      residuals(occupancy[t],support,.5*p.contact_cost,pose,1.);
      // The offset is the finite-response displacement defect at
      // this iterate. Its value stays fixed within a convex solve.
      // Recompute for every trajectory candidate and PAN iteration.
      // Low disagreement carries little weight. Decay after the time
      // required to reverse an acceleration ramp and reach full speed.
      if(offset && p.response_cost>0.) {
        const double a=robot.acce_bound.x()/robot.dt;
        const double tau=a/robot.dual.linear_jerk+robot.max_speed.x()/a;
        const double t0=(t+1)*robot.dt/tau;
        const double r2=offset->squaredNorm();
        const double gain=r2/((r2+p.contact_margin*p.contact_margin)*(1.+t0*t0));
        residuals(occupancy[t],support,.5*p.response_cost*gain,pose+*offset,1.);
      }
      if(!lag.empty()) {
        const auto& z=lag[t];
        const Vec2 x=z.center+z.gain*(pose-z.center);
        residuals(occupancy[t],support,.5*p.inertia_cost,x,z.gain);
      }
    }
    if (!slowing[t].empty()) {
      residuals(slowing[t],half.norm()+p.contact_margin,p.reversal_cost,pose,1.);
    }
    if (!exposure[t].empty()) {
      const double s=time/(robot.dt*robot.T);
      residuals(exposure[t],half.norm()+p.contact_margin,p.exposure_cost/(1.+s*s),pose,1.);
    }
    if (!broad[t].empty()) residuals(broad[t],half.norm(),p.broad_density,pose,1.);
    if (!distribution[t].empty()) residuals(distribution[t],half.norm(),.5*p.motion_density,pose,1.);
    return term;
  }

  // Penalize heading into the silhouette of an observed surface at
  // a predicted pose. For a larger surface it takes longer to reach
  // its tangent. Use the distance to a segment along the body axis,
  // scaled by that measured extent, with zero cost outside support.
  // The foot minimizes distance along the segment; its derivative
  // drops out both in the interior and on a fixed end cap. The GN
  // matrix is PSD. There are no extra time samples or new constraints.
  template<bool derivatives=true>
  NRMP::DensityCost poseCost(int t,const Vec3& q,const NRMPParams& p,double speed,
                             const Vec2* offset=nullptr)const {
    auto term=integrate<derivatives>(t,q.head<2>(),p,offset);
    // Every measured surface inside the original d_min band can
    // contribute, even if a different return already sets the minimum.
    // The yaw derivative includes the active corner's moment arm.
    // The body frame and band are exactly those of the original model.
    if (p.scan_footprint>0. && launch_mass>0. && !measured.empty()) {
      const double time=(t+1)*robot.dt+age;
      const double reach=half.norm()+p.d_min;
      const Mat22 R=rotation(q.z());
      for(const Return& z:measured) {
        const Vec2 delta=z.location+time*z.velocity-q.head<2>();
        if(delta.squaredNorm()>=reach*reach)continue;
        const Vec2 body=R.transpose()*delta;
        Vec2 n;
        const double e=p.d_min-gap(body,derivatives?&n:nullptr);
        if(!(e>0.))continue;
        const double w=p.scan_launch_s>0.?p.scan_footprint*launch_mass*
              slowMass(z.velocity.squaredNorm(),p.reversal_resolution):p.scan_footprint;
        term.cost+=.5*w*e*e;
        if constexpr(derivatives) {
          Vec3 normal;normal.head<2>()=R*n;
          normal.z()=n.y()*body.x()-n.x()*body.y();
          term.axis_grad-=w*e*normal;
          term.axis_hess+=w*(normal*normal.transpose());
        }
      }
    }
    if ((moving[t].empty() && axial[t].empty()) || !(speed>0.))return term;
    const Vec2 h(std::cos(q.z()),std::sin(q.z()));
    // Penalize directional disagreement with nearby advected surfaces.
    // At equal speeds the squared velocity difference is proportional
    // to relative kinetic energy. Use the observed speed for both
    // directions so a stationary surface introduces no heading bias.
    // This scalar residual is invariant to reflections and rotations.
    // No tracking, safety, steering or speed term is reduced.
    for(const Flow& z:moving[t]) {
      const Vec2 d=q.head<2>()-z.center;
      const double support=z.radius+half.norm()+p.surface_support;
      if(d.squaredNorm()>=support*support)continue;
      const double r=d.norm(),v=z.velocity.norm(),e=support-r;
      const Vec2 a=v*h-z.velocity;
      term.cost+=.5*p.flow_heading*e*e*a.squaredNorm();
      if constexpr(derivatives) {
        const Vec2 n=d/std::max(1.e-8,r);
        Eigen::Matrix<double,2,3> jac;
        jac.leftCols<2>()=-a*n.transpose();
        jac.col(2)=e*v*Vec2(-h.y(),h.x());
        term.axis_grad+=p.flow_heading*e*jac.transpose()*a;
        term.axis_hess+=p.flow_heading*jac.transpose()*jac;
      }
    }
    const double fraction=double(t+1)/robot.T;
    const double density=p.axial_density*p.extent_mass*fraction*fraction;
    for(const Disc& z:axial[t]) {
      const Vec2 x=q.head<2>()-z.center;
      const double reach=z.radius*p.axial_scale;
      const double r=z.radius+half.norm()+p.contact_margin;
      if(x.squaredNorm()>=(reach+r)*(reach+r))continue;
      const double s=std::clamp(-x.dot(h),0.,reach);
      const Vec2 u=x+s*h;
      const double d=u.norm();
      if(d>=r)continue;
      const double weight=density*z.radius*z.radius;
      const double e=r-d;
      term.cost+=.5*weight*e*e;
      if constexpr(derivatives) {
        const Vec2 n=u/std::max(1.e-8,d);
        const Vec3 jac(n.x(),n.y(),s*(n.y()*h.x()-n.x()*h.y()));
        term.axis_grad-=weight*e*jac;
        term.axis_hess+=weight*(jac*jac.transpose());
      }
    }
    return term;
  }
  void merge(int t,const Vec3& pose,Mat& fa,Vec& fb)const {
    const Mat22 R=rotation(pose.z());
    // Reserve the nearest original DUNE rows, then use the most restrictive
    // distances from the union of point and fitted-surface supports.
    const int first=fa.rows()/2;
    size_t j0=0,group=0;
    while(j0<samples[t].size()) {
      // One active subgradient of the minimum per surface prevents
      // alternative predictions for one body consuming all the rows.
      const size_t end=ends[t].empty()? j0+1:ends[t][group++];
      double d=std::numeric_limits<double>::infinity();
      Vec2 delta=Vec2::Zero(),n=Vec2::Zero();
      for(;j0<end;++j0) {
        const auto& a=samples[t][j0];
        const Vec2 dx=a.center-pose.head<2>();
        if(dx.squaredNorm()>std::pow(half.norm()+a.radius+1.,2))continue;
        Vec2 gradient;
        const double dist=gap(R.transpose()*dx,&gradient)-a.radius;
        if(dist<d){d=dist;delta=dx;n=gradient;}
      }
      if(!std::isfinite(d))continue;
      int index=-1;
      double worst=d;
      for(int j=first;j<fa.rows();++j) {
        double old=fa.row(j).dot(pose)-fb[j];
        if (old>worst) {worst=old;index=j;}
      }
      if(index<0) continue;
      const Vec2 dir=R*n;
      fa.row(index)<<dir.x(),dir.y(),dir.y()*delta.x()-dir.x()*delta.y();
      fb[index]=fa.row(index).dot(pose)-d;
    }
  }

  // Orthogonal projection of a sampled yaw increment onto the interval
  // consistent with wheel angle travel and angular jerk. Used exclusively
  // to initialize the nonlinear iterations. If the interval is empty,
  // leave the sample unchanged and let the QP enforce its constraints.
  static double sampleYaw(const Robot& r,const Vec2& band,double h,
                          double rate,double accel,const Vec2& trial) {
    const double delta=h*r.dual.command_angular_jerk;
    const double A=r.acce_bound.y()/r.dt;
    const double cone=std::min(r.max_speed.y(),r.dual.rollingCurvature()*trial.x());
    const double lo=std::max({-cone,trial.x()*band.x(),rate+h*std::max(-A,accel-delta)});
    const double hi=std::min({cone,trial.x()*band.y(),rate+h*std::min(A,accel+delta)});
    return lo<=hi?std::clamp(trial.y(),lo,hi):trial.y();
  }

  // Numerical multistart for sequential convex optimization. Score feasible
  // curvature perturbations of the previous iterate under one objective.
  // Neither samples nor the winner are ever sent to the simulator.
  double initialize(Mat3X& s,Mat2X& u,const Mat3X& target,const Vec& speed,
                    const Mat2X& cloud,const Mat2X* flow,const Vec2& before,
                    const Vec2* acc,const NRMPParams& p,double amplitude,
                    const WheelFeedback* feedback,bool extended=false,int refine=0,double command_dt=0.,bool absolute=false,bool curvature_basis=false,const Vec2* reachable=nullptr,
                    bool sample_clock=false,bool sample_slew=false,
                    const Vec2* initial_angles=nullptr,const Mat2X* center=nullptr,double drive_penalty=0.)const {
    const int T=robot.T;
    const double dt=robot.dt;
    std::vector<MotionKernel> kernels;
    kernels.reserve(T);
    for (int k=0;k<T;++k) {
      kernels.emplace_back(k,dt,p,before,feedback);
      kernels.back().responseModel(k,robot,p,feedback,command_dt);
    }
    const auto dock=p.dock(robot,s.col(0),target,speed);
    const Mat2X warm=u;
    Mat2X probe(2,T);
    Mat3X poses(3,T+1);
    poses.col(0)=s.col(0);
    double best=std::numeric_limits<double>::infinity(),choice=0.;
    std::vector<Vec2> local;
    for (int j=0;j<cloud.cols();++j)
      if ((cloud.col(j)-s.col(0).head<2>()).squaredNorm()<std::pow(T*dt*robot.max_speed.x()+half.norm()+p.d_max,2)
          && (!flow || flow->col(j).squaredNorm()<1.e-6)) local.push_back(cloud.col(j));
    auto eval=[&](double yaw,double dv,bool original,double frequency=1.,double dv1=0.,
                  const Mat2X* trial=nullptr,double phase=0.) {
      double J=0.;
      RateForecast response(robot,p,feedback,command_dt);
      RateForecast measured(robot,p,measureResponse(p)?feedback:nullptr,command_dt,true);
      Vec3 actual=poses.col(0);
      Vec2 prev=before;
      Vec2 a=acc ? *acc : Vec2::Zero();
      const Vec2 jerk(robot.dual.command_linear_jerk,robot.dual.command_angular_jerk);
      for (int k=0;k<T;++k) {
        // The QP anchors the first acceleration increment to the shorter
        // command interval. State evolution always uses the prediction grid.
        const double step=sample_clock && !k && command_dt>0.?command_dt:dt;
        Vec2 z=warm.col(k);
        if(!original) {
          Vec2 desired(std::clamp(speed(k)+dv+dv1*std::cos(M_PI*(k+.5)/T),0.,robot.max_speed.x()),
              yaw*std::cos(frequency*(k+.5)*M_PI/T+phase));
          if (trial) desired=trial->col(k);
          Vec2 next;
          for(int axis=0;axis<2;++axis) {
            const double e=desired[axis]-prev[axis],A=robot.acce_bound[axis]/dt;
            const double desired_a=std::copysign(std::min({A,std::abs(e)/step,
                std::sqrt(2.*std::abs(e)*jerk[axis]+.25*step*step*jerk[axis]*jerk[axis])-.5*step*jerk[axis]}),e);
            next[axis]=a[axis]+std::clamp(desired_a-a[axis],-step*jerk[axis],step*jerk[axis]);
          }
          z=prev+step*next;
          z.x()=std::clamp(z.x(),0.,robot.max_speed.x());
          const double bound=std::min(robot.max_speed.y(),robot.dual.rollingCurvature()*z.x());
          z.y()=std::clamp(z.y(),-bound,bound);
          if(sample_slew) {
            const Vec2 band=(!k && reachable)?*reachable:p.angleBand(robot.dual,&prev,step);
            z.y()=sampleYaw(robot,band,step,prev.y(),a.y(),z);
          }
        }
        probe.col(k)=z;
        const Vec2 motion=response.mix(robot,p,prev,z,kernels[k].motion(probe,k));
        poses.col(k+1)=robot.predict(poses.col(k),motion);
        const Vec3 pose=poses.col(k+1);
        Vec2 defect=Vec2::Zero();
        if(measured.enabled) {
          actual=robot.predict(actual,measured.mean(robot,p,prev,z));
          defect=(actual-pose).head<2>();
        }
        const Mat22 R=rotation(pose.z());
        const Vec2 diff=z-prev;
        const Vec2 an=diff/step;
        J+=.5*p.yaw_rate_weight*z.y()*z.y()+
           .5*p.control_change_weight.dot(diff.cwiseAbs2())+
           .5*p.acceleration_change_weight.dot((an-a).cwiseAbs2());
        if(p.wheel_change>0.) J+=p.wheelCost(z,prev,robot.dual,(!k && command_dt>0.) ? command_dt:dt);
        if(center) J+=p.proximalLoss(z-center->col(k));
        if(!k) J+=.5*drive_penalty*z.x()*z.x();
        if(!k && initial_angles) J+=p.steeringCost(z,robot.dual,*initial_angles);
        if(k==0 && (reachable || p.turn_slew_linear>0.)) {
          const Vec2 band=reachable?*reachable:p.angleBand(robot.dual,&prev,command_dt);
          const double e=std::max({0.,band.x()*z.x()-z.y(),z.y()-band.y()*z.x()});
          J+=.5*p.turn_slew_weight*e*e+p.turn_slew_linear*e;
        }
        a=an;prev=z;
        const Vec3 err=pose-target.col(k+1);
        Vec3 metric=p.stateMetric();
        metric.z()=p.headingNorm(speed(k));
        J+=metric.cwiseProduct(err).squaredNorm()+std::pow(p.p_u*(z.x()-speed(k)),2);
        J+=p.stoppingLoss(robot,speed,k,z);
        if(p.speed_spread_cost>0.) J+=p.spreadLoss(k,speed,probe);
        J+=p.capture(robot,speed,target,poses.col(0),k,z.x()).loss;
        J+=p.pathLoss(target,k+1,pose.head<2>()).loss;
        if(speed(k)==0.) {
          J+=dock.position*err.head<2>().squaredNorm()+dock.loss(pose.z())+
             dock.reachLoss(pose,target.col(k+1).head<2>());
          if(p.coast_cost>0.)
            J+=p.coast_cost*p.positionLoss((p.coastPoint(poses,k+1,dt)-target.col(k+1).head<2>()).squaredNorm());
        }
        if(k+1==T) J+=p.end_cost*err.head<2>().squaredNorm();
        if(p.tracking_scale>0.) {
          const double r2=err.head<2>().squaredNorm();
          J+=(metric.x()*metric.x()+(k+1==T?p.end_cost:0.)+
              (speed(k)==0.?dock.position:0.))*(p.positionLoss(r2)-r2);
        }
        double d=p.d_max;
        for(const auto& q:local) {
          const Vec2 delta=q-pose.head<2>();
          if(delta.squaredNorm()<std::pow(half.norm()+p.d_max,2))
            d=std::min(d,gap(R.transpose()*delta));
        }
        for(const auto& arc:samples[k]) {
          const Vec2 delta=arc.center-pose.head<2>();
          if(delta.squaredNorm()<std::pow(half.norm()+arc.radius+p.d_max,2))
            d=std::min(d,gap(R.transpose()*delta)-arc.radius);
        }
        if (p.hasOccupancyCost()) J+=poseCost<false>(k,pose,p,speed(k),measured.enabled?&defect:nullptr).cost;
        if (k+1==T && p.hasContinuation())
          J+=integrate<false>(T,p.extrapolate(poses,T,dt),p).cost;
        J+=p.eta*(p.d_max-d)+.5*p.ro_obs*std::pow(std::max(0.,p.d_min-d),2);
        if(J>=best) return;
      }
      if(J<best) {best=J;s=poses;u=probe;choice=yaw;}
    };
    eval(0.,0.,true);
    if(center) eval(0.,0.,false,0.,0.,center);
    if (best>1.e-4 && (absolute || curvature_basis || !local.empty() || !samples.front().empty())) {
      // A fixed symmetric basis of body controls remains nondegenerate
      // when the sampled position at the endpoint is repeated. Each is
      // evaluated under exactly the same rolled-out loss as the warm start.
      if (absolute) {
        Mat2X trial(2,T);
        for (double a:{.25,.50,.875}) for(double sign:{-1.,1.}) {
          for (double f:{0.,.53,1.}) {
            for (int k=0;k<T;++k) {
              trial(0,k)=a*robot.max_speed.x();
              trial(1,k)=sign*amplitude*std::cos(f*(k+.5)*M_PI/T);
            }
            eval(sign*amplitude,0.,false,0.,0.,&trial);
          }
        }
      }
      for (double v:{0.,-.35*robot.max_speed.x(),-.65*robot.max_speed.x(),-robot.max_speed.x()}) {
        eval(0.,v,false);
        for (double w:{-.5,.5,-1.,1.}) {
          eval(w*amplitude,v,false);
          eval(w*amplitude,v,false,0.);
        }
      }
      if (curvature_basis) {
        // A joint control basis spans the vertices of the rolling cone.
        // Independent yaw and velocity samples miss its tight-radius
        // extremities. Sweep both time orders and angular signs using
        // only axle constraints, then compare by the SAME objective.
        Mat2X trial(2,T);
        const double vmax=robot.max_speed.x();
        const double edge=std::min(vmax,amplitude/robot.dual.rollingCurvature());
        for (double sign:{-1.,1.}) for(double order:{-1.,1.}) {
          for (double phase:{.28,.46,.64}) for(double end:{-.67,.0}) {
            for (int k=0;k<T;++k) {
              const double t=.5+order*((k+.5)/T-.5);
              const double x=std::clamp(.5+(t-phase)*2.4,0.,1.);
              const double mix=x*x*(3.-2.*x);
              trial(0,k)=edge+(vmax-edge)*mix;
              trial(1,k)=sign*amplitude*(1.+(end-1.)*mix);
            }
            eval(sign*amplitude,0.,false,0.,0.,&trial);
          }
        }
      }
      if (extended) {
        // A second temporal basis for the controls makes changes in both
        // curvature and drive observable even at a stopped linearization.
        // Symmetric angular samples and both signs of each time mode.
        const double vmax=robot.max_speed.x();
        for (double v:{-.4*vmax,.2*vmax}) {
          for (double w:{-1.,1.}) {
            for (double a:{-.4,.4}) {
              eval(w*amplitude,v,false,.68,a*vmax);
              eval(w*amplitude,v,false,1.35,a*vmax);
            }
          }
        }
      }
      if (refine>0) {
        // Search additional phase and frequency modes of both controls.
        // Every point is scored on an integrated trajectory by eval().
        // Neither the reference nor the feasible set is altered.
        Mat2X shifted=warm;
        const double step=std::clamp(command_dt/dt,0.,1.);
        for(int k=0;k+1<T;++k) shifted.col(k)+=step*(warm.col(k+1)-warm.col(k));
        eval(0.,0.,false,0.,0.,&shifted);
        for(double w:{-amplitude,amplitude}) {
          for(double phase:{-.71,.71}) {
            for(double dv:{0.,-.28,-.5})eval(w,dv,false,1.,0.,nullptr,phase);
          }
        }
        for(int round=0;round<refine;++round) {
          for (int f:{0,1,2}) for(int axis:{1,0}) {
            const Mat2X base=u;
            const double h=std::ldexp(.32*robot.max_speed(axis),-round);
            Mat2X trial=base;
            for (double sign:{-1.,1.}) {
              for (int k=0;k<T;++k)
                trial(axis,k)=base(axis,k)+sign*h*std::cos(f*(k+.5)*M_PI/T);
              eval(choice,0.,false,0.,0.,&trial);
            }
          }
        }
      }
    }
    return choice;
  }
};
}  // namespace neupan
