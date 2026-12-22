// SPDX-License-Identifier: GPL-3.0-or-later
#include "neupan/dynamic_prediction.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <stdexcept>
#ifdef NEUPAN_STAGE_TIMING
#include <cstdio>
#include <cstdlib>
#endif

namespace neupan {
namespace {
// The median suppresses changes along the silhouette. Compare surfaces in
// the world frame, so a static post does not move just because the car turns.
double medianSurfaceShift(const Mat2X& current,const Mat2X& previous) {
  std::vector<double> residuals;
  residuals.reserve(current.cols());
  for (int i=0;i<current.cols();++i)
    residuals.push_back((previous.colwise()-current.col(i)).colwise().squaredNorm().minCoeff());
  auto middle=residuals.begin()+residuals.size()/2;
  std::nth_element(residuals.begin(),middle,residuals.end());
  return std::sqrt(*middle);
}
// Different beams hit different places on a fixed wall as the viewpoint
// changes. Test translation against the visible surface between neighbouring
// returns, in both directions, so a sliding visibility boundary isn't motion.
bool translatedSurface(const Mat2X& points,const Mat2X& previous,
                       double spacing,double noise) {
  int on_surface=0;
  for (int i=0;i<points.cols();++i) {
    const Vec2 pt=points.col(i);
    bool matched=false;
    for (int j=0;j<previous.cols() && !matched;++j) {
      const Vec2 delta=pt-previous.col(j);
      matched=delta.squaredNorm()<=noise*noise;
      if (matched || !j) continue;
      const Vec2 edge=previous.col(j-1)-previous.col(j);
      const double l2=edge.squaredNorm();
      if (l2<1.e-10 || l2>spacing*spacing) continue;
      const double u=delta.dot(edge)/l2;
      matched=u>=0. && u<=1. && (delta-u*edge).squaredNorm()<=noise*noise;
    }
    if (matched && ++on_surface*2>=points.cols()) return false;
  }
  return true;
}
// Grazing incidence or a sensor turning around a corner can slide a short
// cluster along a fixed face, even without overlap between the beam returns.
// Look for a straight face still anchored in the preceding world-frame scan.
// Limit extrapolation to one beam-clustering gap. Curved silhouettes and a
// translating face moving normal to itself still need the usual motion test.
bool anchoredFace(const Eigen::Ref<const Mat2X>& face,const Mat2X& history,double gap,double noise,
                  int min_hits=1) {
  if (face.cols()<4) return false;
  const Vec2 origin=face.col(0),edge=face.col(face.cols()-1)-origin;
  const double length=edge.norm();
  if (length<gap) return false;
  const Vec2 axis=edge/length,normal(-axis.y(),axis.x());
  for (int i=1;i+1<face.cols();++i)
    if (std::abs(normal.dot(face.col(i)-origin))>noise*.5) return false;
  int hits=0;
  for (int i=0;i<history.cols();++i) {
    const Vec2 relative=history.col(i)-origin;
    const double along=axis.dot(relative);
    if (along<-gap-noise || along>length+gap+noise || std::abs(normal.dot(relative))>noise) continue;
    if (++hits>=min_hits) return true;
  }
  return false;
}
// Fit a compact curved surface in the scan frame translated to its mean.
// A changing visible arc can displace the centroid by more than the actual
// motion. Only use this additional cue for well-conditioned, low-error arcs.
bool fitArc(const Mat2X& points,double noise,double limit,Vec2& center,double& radius,double& precision) {
  if (points.cols()<6) return false;
  const Vec2 mean=points.rowwise().mean();
  Eigen::Matrix2d moment=Eigen::Matrix2d::Zero();
  Vec2 rhs=Vec2::Zero();
  for (int i=0;i<points.cols();++i) {
    const Vec2 q=points.col(i)-mean;
    moment.noalias()+=q*q.transpose();
    rhs+=.5*q.squaredNorm()*q;
  }
  const double a=moment(0,0),b=moment(0,1),d=moment(1,1);
  const double det=a*d-b*b;
  if (det<=1e-3*(a+d)*(a+d)) return false;
  center=mean+Vec2(d*rhs.x()-b*rhs.y(),a*rhs.y()-b*rhs.x())/det;
  const auto distances=(points.colwise()-center).colwise().norm().eval();
  radius=distances.mean();
  // Many consistent hits constrain a curved surface more accurately than
  // a single ray. Penalize incomplete or noisy fits by the conditioning of
  // the normal matrix. Do not use sub-beam precision for unstructured scans.
  const double residual=(distances.array()-radius).abs().maxCoeff();
  precision=noise/std::sqrt(double(points.cols()))+residual*(a+d)/std::sqrt(det);
  return radius>noise && radius<=limit && residual<noise*.5;
}
} // namespace
const DynamicPrediction::Output& DynamicPrediction::update(const Mat2X& points,double stamp) {
  if (std::abs(stamp-last_stamp_)<1e-7) {
    // A malformed retransmission may change the point count without advancing
    // time. Keep its measured geometry, but never fabricate a velocity or
    // reuse a differently sized velocity matrix in PAN.
    if (points.cols()!=last_points_.cols() || !points.isApprox(last_points_,1e-10)) {
      output_.velocities=Mat2X::Zero(2,points.cols());output_.route_points=points;
      if (options_.acceleration_preview>0.) output_.speed_growth=Mat2X::Zero(2,points.cols());
      output_.moving_centers.clear();output_.flows.clear();output_.occluded.clear();output_.surfaces.clear();output_.moving_tracks=0;
    }
    return output_;
  }
  if (!std::isfinite(stamp)) throw std::invalid_argument("invalid obstacle timestamp");
  if (stamp<last_stamp_ || (last_stamp_>=0. && stamp-last_stamp_>.4)) reset();
  last_stamp_=stamp;
  last_points_=points;
  output_.velocities=Mat2X::Zero(2,points.cols());output_.moving_tracks=0;
  if (options_.acceleration_preview>0.) output_.speed_growth=Mat2X::Zero(2,points.cols());
  output_.moving_centers.clear();
  output_.occluded.clear();output_.surfaces.clear();
  output_.flows.clear();
  output_.route_points=points;
  if (!options_.enabled) return output_;
  tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),[&](const auto& t){
    return stamp-t.last_seen>.6;}),tracks_.end());
  using Key=std::pair<int,int>;
  struct Hash {size_t operator()(const Key& p) const {
    return std::hash<int>{}(p.first)^(std::hash<int>{}(p.second)*0x9e3779b9u);}};
  const double radius=options_.cluster_distance;
  const auto key=[&](const Vec2& p){return Key{int(std::floor(p.x()/radius)),int(std::floor(p.y()/radius))};};
  std::unordered_map<Key,std::vector<int>,Hash> cells;
  for (int i=0;i<points.cols();++i) if (points.col(i).allFinite()) cells[key(points.col(i))].push_back(i);
  std::vector<bool> visited(points.cols(),false),matched(tracks_.size(),false);
  std::vector<Vec2> extra;
  for (int root=0;root<points.cols();++root) {
    if (visited[root] || !points.col(root).allFinite()) continue;
    std::vector<int> component{root};visited[root]=true;
    for (size_t j=0;j<component.size();++j) {
      const Vec2 p=points.col(component[j]);const auto k=key(p);
      for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) {
        const auto it=cells.find({k.first+dx,k.second+dy});if (it==cells.end()) continue;
        for (int n:it->second) if (!visited[n] && (p-points.col(n)).squaredNorm()<=radius*radius) {
          visited[n]=true;component.push_back(n);
        }
      }
    }
    // Few rays on a partly visible corner can slide from one object
    // to another. Require support before assigning motion. All returns
    // still populate the measured point set for DUNE/NRMP.
    if (int(component.size())<options_.min_motion_points) continue;
    // Flood-fill order is not scan order. Interpolate only neighbouring
    // rays on one surface, never chords across a partially occluded disc.
    if (options_.useMotionHistory()) std::sort(component.begin(),component.end());
    Mat2X component_points(2,component.size());
    for (size_t n=0;n<component.size();++n) component_points.col(n)=points.col(component[n]);
    Vec2 center=Vec2::Zero();
    for (int n:component) center+=points.col(n);
    center/=double(component.size());
    double extent=0.;for (int n:component) extent=std::max(extent,(points.col(n)-center).norm());
    // Connected walls and large static surfaces are not pedestrian tracks.
    if (extent>options_.max_cluster_radius) continue;
    // Use the fitted centre instead of a viewing-angle-dependent centroid.
    // Never feed an assumed radius, simulated velocity or actor ID into PAN.
    Vec2 arc_center=Vec2::Zero();
    double arc_radius=0.,precision=0.;
    const bool need_arc=options_.encounter_prediction ||
        (options_.stationary_confirm>0. && options_.useMotionHistory());
    const bool valid_arc=need_arc && fitArc(component_points,options_.static_match_distance,
                                            options_.max_cluster_radius,arc_center,arc_radius,precision);
    const bool fitted=options_.encounter_prediction && valid_arc;
    if (fitted) center=arc_center;
    int best=-1;double distance=std::numeric_limits<double>::infinity();
    for (size_t i=0;i<tracks_.size();++i) if (!matched[i]) {
      const auto& t=tracks_[i];const double dt=stamp-t.last_seen;
      const double d=(center-t.center-t.velocity*dt).norm();
      if (d<.2+options_.max_speed*dt && d<distance) {distance=d;best=int(i);}
    }
    if (best<0) {
      if (tracks_.size()>=32) continue;
      Track t;t.id=++next_id_;t.center=center;t.last_seen=stamp;t.history.emplace_back(stamp,center);
      t.observed_points=component_points;
      if (options_.stationary_confirm>0.) t.surfaces.emplace_back(stamp,component_points);
      if (fitted) {
        t.arc_centers.emplace_back(stamp,center);
        t.arc_radius=arc_radius;
        t.arc_precision=precision;
        output_.surfaces.push_back({center,Vec2::Zero(),arc_radius,0.,false,Vec2::Zero(),Vec2::Zero(),t.id});
      }
      tracks_.push_back(t);matched.push_back(true);
      continue;
    }
    matched[best]=true;auto& track=tracks_[best];
    const double dt=stamp-track.last_seen;
    Vec2 measured=(center-track.center)/std::max(dt,1e-3);
    const bool discontinuous=options_.useMotionHistory() &&
        (dt>.30 || measured.norm()*dt>options_.max_speed*dt+options_.static_match_distance*2.);
    if (discontinuous) {
      // A split/merge or an association jump is not evidence of translation.
      // In particular do not transfer the previous pedestrian's identity to
      // a chair that emerges behind them. The raw return remains in PAN.
      track=Track{};track.id=++next_id_;
      measured.setZero();
    }
    if (measured.norm()>options_.max_speed) measured*=options_.max_speed/measured.norm();
    // A rotating viewpoint changes a static cluster's visible centroid. If
    // most returns still match the previous WORLD surface, that is visibility
    // change rather than obstacle translation. Do not inflate static corners.
    if (track.observed_points.cols()>0 &&
        medianSurfaceShift(component_points,track.observed_points)<=options_.static_match_distance)
      measured.setZero();
    track.observed_points=std::move(component_points);
    track.velocity=options_.velocity_alpha*measured+(1.-options_.velocity_alpha)*track.velocity;
    track.center=center;track.last_seen=stamp;
    if (options_.stationary_confirm>0. && dt>.30) {
      // A missing scan interval cannot count as evidence of stillness.
      track.history.clear();track.surfaces.clear();track.slow_samples=track.moving_samples=0;
      track.stationary=false;
    }
    track.history.emplace_back(stamp,center);
    while (!track.history.empty() && stamp-track.history.front().first>options_.history_horizon)
      track.history.pop_front();
    // One visibility jump must not declare a long-observed static object
    // dynamic. Require fresh, consecutive displacement evidence instead of
    // counting the track's total number of observations.
    track.moving_samples=measured.norm()>options_.moving_speed && track.velocity.norm()>options_.moving_speed
        ? track.moving_samples+1 : 0;
    if (options_.stationary_confirm==0. && track.moving_samples>=options_.confirmation_frames) {
      track.moving_until=stamp+options_.moving_hold;
      track.direction=track.velocity.normalized();
    }
    Vec2 growth=Vec2::Zero();
    if (options_.stationary_confirm>0.) {
      // Estimate direction over several world-frame scans. A slow pedestrian's
      // frame-to-frame surface displacement can straddle the static noise floor.
      auto start=track.history.begin();
      while (start+1!=track.history.end() && stamp-(start+1)->first>=.55) ++start;
      const double span=stamp-start->first;
      const Vec2 displacement=center-start->second;
      const double slow=.5*options_.moving_speed;
      const bool coherent=span>=.4 && displacement.norm()>std::max(slow*span,3.*options_.static_match_distance);
      auto& surfaces=track.surfaces;
      surfaces.emplace_back(stamp,track.observed_points);
      while (surfaces.size()>1 && surfaces[1].first<=start->first) surfaces.pop_front();
      // A person can move several centimetres across the route without any
      // single scan exceeding the noise floor. Require repeated translation
      // of the surface, not just a changing visible centroid.
      const auto& old=surfaces.front().second;
      const bool rapid=track.moving_samples>=options_.confirmation_frames;
      const double noise=1.8*options_.static_match_distance;
      const bool shifted=(coherent || rapid) && surfaces.front().first==start->first &&
          translatedSurface(track.observed_points,old,radius,noise) &&
          translatedSurface(old,track.observed_points,radius,noise);
      // An expanding silhouette can move its centroid while one rim
      // remains stationary. Require a consistent world-frame translation
      // over multiple independent frames, not a single visibility jump.
      bool consistent=true;
      if (options_.useMotionHistory() && shifted) {
        int advances=0;
        const Vec2 direction=displacement.normalized();
        for (auto it=start+1;it!=track.history.end();++it) {
          const double step=(it->second-(it-1)->second).dot(direction);
          if (step>options_.static_match_distance) ++advances;
        }
        consistent=advances>=options_.confirmation_frames;
        if (consistent) {
          const auto& current=track.observed_points;
          const Mat2X aligned=current.colwise()-displacement;
          const double unshifted=medianSurfaceShift(current,old)+medianSurfaceShift(old,current);
          const double shifted_error=medianSurfaceShift(aligned,old)+medianSurfaceShift(old,aligned);
          consistent=shifted_error+options_.static_match_distance<unshifted;
          if (consistent && !track.observed_motion) {
            // When the scanner leaves a corner, the current straight face
            // can lose its last link to the older, perpendicular face. Its
            // near rim slides while the other endpoint stays fixed in the
            // world. Require three collinear returns on the preceding scan,
            // one stationary endpoint and a change in visible length. Do not
            // apply this to moving arcs or a translating face of fixed size.
            if (options_.encounter_prediction && !fitted && surfaces.size()>=2) {
              const auto& prev=surfaces[surfaces.size()-2].second;
              const auto end=[](const Mat2X& m) { return m.col(m.cols()-1); };
              const double tol=options_.static_match_distance;
              const double old_length=(end(prev)-prev.col(0)).norm();
              const double length=(end(current)-current.col(0)).norm();
              if (std::abs(length-old_length)>3.*tol &&
                  ((current.col(0)-prev.col(0)).norm()<tol || (end(current)-end(prev)).norm()<tol) &&
                  anchoredFace(current,prev,radius,.5*tol,3))
                consistent=false;
            }
            // A corner can leave the first scan's field of view entirely.
            // Check independent earlier surfaces within the same baseline.
            for (const auto& sample:surfaces) {
              if (stamp-sample.first<.5*span) break;
              // A few rays may wrap onto the second side of a corner.
              // Keep at least six collinear points. Each extra omitted
              // endpoint needs another hit on the older, fixed line.
              const double tol=options_.static_match_distance;
              bool corner=false;
              if (options_.encounter_prediction && !fitted) {
                for (int trim=1;trim<=2 && current.cols()-trim>=6 && !corner;++trim) {
                  const int count=current.cols()-trim;
                  corner=anchoredFace(current.leftCols(count),sample.second,radius,tol,trim+1) ||
                         anchoredFace(current.rightCols(count),sample.second,radius,tol,trim+1);
                }
              }
              if (corner || anchoredFace(current,sample.second,radius,options_.static_match_distance) ||
                  anchoredFace(sample.second,current,radius,options_.static_match_distance)) {
                consistent=false;
                break;
              }
            }
          }
        }
      }
      const bool translated=coherent && shifted && consistent;
      track.slow_samples=translated ? track.slow_samples+1 : 0;
      if ((rapid && shifted && consistent) || track.slow_samples>=options_.confirmation_frames) {
        if (rapid && !translated) track.direction=track.velocity.normalized();
        track.observed_motion=true;
        track.stationary=false;
      }
      if (track.observed_motion && translated && !track.stationary) {
        track.direction=displacement.normalized();
        if (track.slow_samples>=options_.confirmation_frames && measured.isZero(1e-8) &&
            displacement.norm()<=span*options_.max_speed)
          track.velocity+=options_.velocity_alpha*displacement/span;
      }
      // Recognize the start of motion before single-frame centroid speed
      // becomes reliable. Never infer movement from a single new silhouette.
      if (options_.useMotionHistory()) {
        auto& arcs=track.arc_centers;
        const double tol=options_.static_match_distance;
        if (!valid_arc) {
          arcs.clear();
        } else {
          const Vec2& c=arc_center;
          const double r=arc_radius;
          if (std::abs(track.arc_radius-r)>tol ||
              (!arcs.empty() && (stamp-arcs.back().first>.30 ||
               (c-arcs.back().second).norm()>options_.max_speed*dt+tol))) arcs.clear();
          track.arc_radius=r;
          arcs.emplace_back(stamp,c);
          while (arcs.size()>1 && arcs[1].first<=start->first) arcs.pop_front();
          auto first=arcs.begin();
          if (options_.velocity_window>0.) {
            while (first+1!=arcs.end() && stamp-(first+1)->first>=options_.velocity_window-1e-6) ++first;
          }
          const Vec2 change=c-first->second;
          const double elapsed=stamp-first->first;
          const double threshold=std::max(precision,track.arc_precision);
          track.arc_precision=precision;
          if (int(arcs.size())>options_.confirmation_frames && change.norm()>threshold &&
              change.norm()<=options_.max_speed*elapsed+tol) {
            const Vec2 dir=change.normalized();
            bool steady=true;
            for (int j=1;j<=options_.confirmation_frames;++j) {
              const auto k=arcs.size()-j;
              const Vec2 step=arcs[k].second-arcs[k-1].second;
              steady=steady && step.dot(dir)>std::max(1.e-5,.8*step.norm());
            }
            if (steady) {
              track.observed_motion=true;track.stationary=false;
              track.direction=dir;
              track.velocity=change/elapsed;
              // A late crossing can accelerate while the fitted velocity
              // still averages earlier, nearly stationary samples. Estimate
              // a leading speed hypothesis from two consecutive intervals
              // of the same arc. Keep the measured velocity as the centre.
              if (options_.acceleration_preview>0. && arcs.size()>=3) {
                const auto& middle=arcs[arcs.size()-2];
                const auto& old=arcs[arcs.size()-3];
                const double h=stamp-middle.first, prev=middle.first-old.first;
                const double now_speed=dir.dot(c-middle.second)/h;
                const double last_speed=dir.dot(middle.second-old.second)/prev;
                const double acc=2.*(now_speed-last_speed)/(h+prev);
                if (last_speed>0. && now_speed>last_speed &&
                    now_speed<=options_.max_speed && (now_speed-last_speed)*h>threshold) {
                  const double extra=std::min(acc*options_.acceleration_preview,
                                              options_.max_speed-track.velocity.norm());
                  growth=std::max(0.,extra)*dir;
                }
              }
            }
          }
        }
      }
      if (track.observed_motion && !track.stationary) {
        // The object's position has to stay within the noise envelope over
        // the entire window. An instantaneous zero at a reversal is insufficient.
        double drift=0.;
        for (auto it=track.history.rbegin();it!=track.history.rend();++it) {
          drift=std::max(drift,(center-it->second).norm());
          if (stamp-it->first>=options_.stationary_confirm-1e-6) {
            track.stationary=drift<=2.5*options_.static_match_distance;
            if (track.stationary) track.stationary_since=stamp;
            break;
          }
        }
      }
      if (fitted) {
        if (track.observed_motion && track.velocity.norm()>.035 && !track.stationary)
          track.last_motion=stamp;
        const double quiet=track.last_motion<0. ? 0. : stamp-track.last_motion;
        const Vec2 flow=track.observed_motion && !track.stationary ? track.velocity : Vec2::Zero();
        output_.surfaces.push_back({center,flow,arc_radius,quiet,track.last_motion>=0.,
                                    growth,track.velocity,track.id});
      }
      if (!track.observed_motion) continue;
      if (track.stationary) {
        // A former mover still occupies space. Route planning sees its actual
        // returns immediately, without the old crossing history or forecast.
        const int n=int(points.cols()+extra.size());
        output_.flows.push_back({Vec2::Zero(),track.direction,std::move(component),n,n,true,stamp-track.stationary_since});
        continue;
      }
    } else if (stamp>track.moving_until) continue;
#ifdef NEUPAN_STAGE_TIMING
    static const bool flow_trace=std::getenv("NEUPAN_FLOW_TRACE")!=nullptr;
    if (flow_trace) {
      std::fprintf(stderr,"FLOW,%.3f,%.5f,%.5f,%.5f,%.5f,%d,%.5f,%zu",
          stamp,center.x(),center.y(),track.velocity.x(),track.velocity.y(),
          int(fitted),arc_radius,component.size());
      for (int index:component) std::fprintf(stderr,",%.5f,%.5f",points(0,index),points(1,index));
      std::fprintf(stderr,"\n");
    }
#endif
    ++output_.moving_tracks;
    output_.moving_centers.push_back(center);
    for (int n:component) {
      output_.velocities.col(n)=track.velocity;
      if (options_.acceleration_preview>0.) output_.speed_growth.col(n)=growth;
    }
    // In NRMP mode every stage gets its own forecast through PAN. Do not
    // also inject a spatial union of past and future positions into routing.
    if (options_.nrmp_primary) continue;
    const int begin=int(points.cols()+extra.size());
    // A conservative short occupancy tube seeds the local reference. The PAN
    // QP separately uses stage-aligned p+i*dt*v, not this all-time union.
    for (int stage=0;stage<=3;++stage) {
      const double t=options_.horizon*stage/3.;
      const Vec2 predicted=center+track.velocity*t;
      const double r=extent+.03+options_.uncertainty+options_.uncertainty_growth*t;
      for (int a=0;a<16;++a) {
        const double angle=2.*std::acos(-1.)*a/16.;
        extra.push_back(predicted+r*Vec2(std::cos(angle),std::sin(angle)));
      }
    }
    // Recently traversed space remains a reference buffer during brief pauses
    // and reversals. It never enters the measured-distance stop or PAN points.
    double last_history=-1.;
    for (const auto& seen:track.history) {
      if (seen.first-last_history<.19) continue;
      last_history=seen.first;
      const double r=extent+.03+options_.uncertainty;
      for (int a=0;a<16;++a) {
        const double angle=2.*std::acos(-1.)*a/16.;
        extra.push_back(seen.second+r*Vec2(std::cos(angle),std::sin(angle)));
      }
    }
    if (options_.crossing_horizon>0.)
      output_.flows.push_back({track.velocity,track.direction,std::move(component),
                              begin,int(points.cols()+extra.size())});
  }
  // Do not erase a crossing just because the forward sensor has passed
  // its bearing. Forecast only short dropouts of observed, translating arcs.
  // They are kept separate from the measured cloud and hard-stop input.
  if (options_.coast_duration>0.) {
    for (const Track& t:tracks_) {
      const double age=stamp-t.last_seen;
      if (age<1.e-6 || age>options_.coast_duration+1.e-6 || t.arc_centers.empty() ||
          !t.observed_motion || t.stationary || t.velocity.norm()<=options_.moving_speed) continue;
      const Vec2 center=t.center+age*t.velocity;
      const bool seen=std::any_of(output_.surfaces.begin(),output_.surfaces.end(),
          [&](const Surface& s) {return (s.center-center).norm()<t.arc_radius+s.radius;});
      if (!seen) output_.occluded.push_back({center,t.velocity,t.arc_radius,t.id});
    }
  }
  output_.route_points.conservativeResize(2,points.cols()+extra.size());
  for (size_t i=0;i<extra.size();++i) output_.route_points.col(points.cols()+i)=extra[i];
  return output_;
}

void CrossingGuard::update(const DynamicPrediction::Output& p,double stamp,
    const Vec3& pose,double length,double width,double margin,double speed,
    double stop_distance,const DynamicPredictionOptions& options,
    const Vec2* segment_start,const Vec2* segment_end,double measured_speed) {
  const Vec2 forward(std::cos(pose.z()),std::sin(pose.z()));
  const Vec2 left(-forward.y(),forward.x());
  std::vector<bool> skip(p.route_points.cols(),false);
  conflict_=yielding_stopped_=false;
  const bool observe=options.stationary_confirm>0.;
  // A small steering correction may already have turned the sensor away
  // from the occupied route. Classify motion on the original segment. Keep
  // every collision and braking test in the instantaneous vehicle frame.
  Vec2 axis=forward,origin=pose.head<2>();
  double route_end=std::numeric_limits<double>::infinity();
  if (observe && segment_start && segment_end && (*segment_end-*segment_start).norm()>1e-5) {
    axis=(*segment_end-*segment_start).normalized();
    origin=*segment_start;
    route_end=(*segment_end-origin).norm();
  }
  const Vec2 normal_to_route(-axis.y(),axis.x());
  observing_=oncoming_=false;forward_gap_=-1.;
  if (!observe || stamp<last_stamp_ || stamp-last_stamp_>.4 ||
      (bypass_center_-pose.head<2>()).dot(bypass_axis_)<-.5*length-margin)
    bypassing_=false;
  if (stamp<last_stamp_ || stamp-last_stamp_>.4 || stamp>shift_until_) side_shift_.setZero();
  if (stamp<last_stamp_ || stamp-last_stamp_>.4 || std::abs(measured_speed)>=.01)
    paused_since_=-1.;
  bool close_blocker=false;
  std::vector<Vec2> swept;
  for (const auto& flow:p.flows) {
    if (flow.returns.empty()) continue;
    Vec2 center=Vec2::Zero();
    double gap=std::numeric_limits<double>::infinity();
    bool in_lane=false,occupies_route=false;
    const bool across=std::abs(flow.direction.dot(normal_to_route))>
                      .5*std::abs(flow.direction.dot(axis));
    if (observe) {
      for (int i:flow.returns) {
        const Vec2 pt=p.route_points.col(i);
        center+=pt;
        const Vec2 rel=pt-pose.head<2>();
        const double x=rel.dot(axis);
        gap=std::min(gap,x-.5*length);
        auto overlaps=[&](double y,const Vec2& side) {
          const double vy=flow.velocity.dot(side);
          const double closest=std::abs(vy)>1e-6 ? std::clamp(-y/vy,0.,options.crossing_horizon) : 0.;
          return std::abs(y+closest*vy)<.5*width+margin;
        };
        if (x>0. && (pt-origin).dot(axis)<=route_end &&
            overlaps((pt-origin).dot(normal_to_route),normal_to_route)) occupies_route=true;
        if (occupies_route || (rel.dot(forward)>0. && overlaps(rel.dot(left),left))) in_lane=true;
      }
      center/=double(flow.returns.size());
      if (flow.stationary) {
        // A pedestrian who forced braking can pause and resume inside the
        // restart corridor. Do not launch a sharp turn beside them. The
        // extra evidence is bounded per track, so a permanent obstruction
        // reaches the normal spatial search even if it never moves again.
        const double close=margin+stop_distance+speed*options.crossing_horizon+.5*length;
        // A stopped crossing can reverse toward the selected bypass.
        // If less than two body lengths plus braking room remain, wait for
        // a bounded second observation before committing to that flank.
        if (options.adaptive_yield && across && occupies_route && !bypassing_ &&
            gap<=2.*length+stop_distance+width+margin) {
          // A jerk-limited stop takes a substantial part of this interval.
          // Observe from measured standstill; count the release debounce in
          // the same budget and never wait indefinitely for velocity feedback.
          close_blocker=true;
          if (paused_since_<0. && std::abs(measured_speed)<.01) paused_since_=stamp;
          const double tick=std::clamp(stamp-last_stamp_,0.,.30);
          const double budget=std::max(0.,2.*options.stationary_confirm-
              (options.release_frames-1)*tick);
          const double elapsed=paused_since_<0. ? 0. : stamp-paused_since_;
          if (elapsed+1e-6<budget &&
              flow.stationary_seconds<budget+2.*options.crossing_horizon) {
            yielding_stopped_=conflict_=true;
            if (forward_gap_<0. || gap<forward_gap_) forward_gap_=gap;
            continue;
          }
        }
        if (waiting_ && across && occupies_route && gap<=close &&
            flow.stationary_seconds<options.close_yield_hold) {
          yielding_stopped_=conflict_=true;
          if (forward_gap_<0. || gap<forward_gap_) forward_gap_=gap;
          continue;
        }
        // A transient turn during rejoining can point straight at a chair
        // beside the route. A static return there is still a spatial obstacle,
        // but cannot restart the stopped-pedestrian speed limit.
        if (occupies_route && gap<=options.observation_distance &&
            (!bypassing_ || (center-bypass_center_).norm()>length)) {
          bypass_center_=center;bypass_axis_=axis;bypassing_=true;
          // If both sides are feasible, pass behind the last measured
          // transverse motion. A pedestrian may resume in the same direction.
          preferred_side_=options.adaptive_yield && across ?
              (flow.direction.dot(normal_to_route)>0. ? -1 : 1) : 0;
        }
        continue;
      }
      if (bypassing_ && (center-bypass_center_).norm()<length) bypassing_=false;
    }
    const bool approaching=options.adaptive_yield && !across &&
        flow.direction.dot(axis)<0.;
    if (approaching && gap>=0. && gap<=options.observation_distance &&
        std::abs((center-pose.head<2>()).dot(left))<width+margin+options.max_cluster_radius) {
      oncoming_=observing_=true;
      if (forward_gap_<0. || gap<forward_gap_) forward_gap_=gap;
    }
    // A circular tube around a cluster double counts its visible extent on
    // the near side. For separated oncoming lanes sweep the measured surface
    // along its motion instead. Keep the full tube for head-on or merging traffic.
    const double pad=options.oncoming_side_buffer;
    // For a parallel approaching track, shift the rolling target just
    // enough to share the lane. Both the near surface and the free flank
    // are measured. Never discard the raw points from proximity or PAN.
    if (approaching && pad>0. && flow.direction.dot(axis)<-.97 &&
        gap>=0. && gap<=options.observation_distance) {
      const double sign=(center-origin).dot(normal_to_route)>0. ? 1. : -1.;
      double near=std::numeric_limits<double>::infinity(),room=near;
      for (int i:flow.returns) {
        const double y=sign*(p.route_points.col(i)-origin).dot(normal_to_route);
        near=std::min(near,y+std::min(0.,sign*flow.velocity.dot(normal_to_route)*options.horizon));
      }
      for (int i=0;i<p.velocities.cols();++i) {
        const Vec2 rel=p.route_points.col(i)-pose.head<2>();
        const double y=-sign*(p.route_points.col(i)-origin).dot(normal_to_route);
        if (y>0. && rel.dot(axis)>-.5*length && rel.dot(axis)<gap+length)
          room=std::min(room,y-.5*width-margin);
      }
      const double shift=.5*width+margin+pad-near;
      if (near>.5*width+pad && shift>0. && shift<=std::min(.5*width,room)) {
        side_shift_=-sign*shift*normal_to_route;
        shift_until_=stamp+options.moving_hold;
        for (int i:flow.returns) skip[i]=true;
        std::fill(skip.begin()+flow.buffer_begin,skip.begin()+flow.buffer_end,true);
        continue;
      }
    }
    if (pad>0. && !across && (observe || flow.velocity.dot(forward)<-options.moving_speed) &&
        flow.direction.dot(axis)<-.9) {
      const Vec2 normal(flow.direction.y(),-flow.direction.x());
      const Vec2 first=p.route_points.col(flow.returns.front())-pose.head<2>();
      const double sign=first.dot(observe ? left : normal)>=0. ? 1. : -1.;
      bool separate=true;
      for (int i:flow.returns) {
        const Vec2 r=p.route_points.col(i)-pose.head<2>();
        // Do not extrapolate a noisy bearing all the way to the robot.
        // Bound the lateral sweep over the actual prediction interval.
        const double side=observe ? sign*(r+flow.velocity*options.horizon).dot(left)
                                  : sign*r.dot(normal);
        if (side<.5*width+.5*margin || sign*r.dot(left)<.5*width ||
            sign*(r+flow.velocity*options.horizon).dot(left)<.5*width) {
          separate=false;break;
        }
      }
      if (separate) {
        oncoming_=true;
        std::fill(skip.begin()+flow.buffer_begin,skip.begin()+flow.buffer_end,true);
        for (int i:flow.returns) {
          for (int k=0;k<=3;++k)
            swept.push_back(p.route_points.col(i)+flow.velocity*(options.horizon*k/3.)-sign*pad*normal);
        }
        continue;
      }
    }
    const bool inbound=options.adaptive_yield && across && gap>0. &&
        (center-pose.head<2>()).dot(left)*flow.velocity.dot(left)<0. &&
        std::abs((center-pose.head<2>()).dot(left))<.5*width+margin+
          options.max_speed*options.crossing_horizon;
    // Near the braking envelope a slowly starting pedestrian can still
    // accelerate across the car before its rear clears the crossing.
    if (inbound && gap<=stop_distance+margin &&
        std::abs((center-pose.head<2>()).dot(left))<.5*width+margin+
           options.max_speed*options.crossing_horizon)
      conflict_=true;
    if (observe && (in_lane || inbound) && gap<=options.observation_distance && across) {
      if (!observing_ || gap<forward_gap_) forward_gap_=gap;
      observing_=true;
    }
    // Keep oncoming traffic in the detour search. A pedestrian who pauses
    // mid-crossing retains the last confirmed direction until the track expires.
    if (!across && !approaching) continue;
    // A distant approaching lane occupant gets an observation interval.
    // Keep measured points in the optimizer and use closing speed below
    // for a person who does not yield. A stationary track is routed above.
    const double vx=flow.velocity.dot(forward),vy=flow.velocity.dot(left);
    for (int i:flow.returns) {
      skip[i]=true;
      const Vec2 rel=p.route_points.col(i)-pose.head<2>();
      // Intersect the occupancy intervals on both body axes. The leading
      // face includes the distance required to stop and advances at the
      // approach speed. A departing return behind the side edge leaves now.
      double enter=0.,exit=options.crossing_horizon;
      if (approaching) {
        // Restrict extrapolation of longitudinal closing to the reaction
        // and stopping interval. A side step clears the measured strip.
        exit=std::min(exit,stop_distance/std::max(speed,1e-6));
      }
      const auto inside=[&](double separation,double rate) {
        // separation + rate*t <= 0
        if (rate>1e-8) exit=std::min(exit,-separation/rate);
        else if (rate< -1e-8) enter=std::max(enter,-separation/rate);
        else if (separation>0.) return false;
        return enter<=exit;
      };
      const double x=rel.dot(forward),y=rel.dot(left);
      // For a pedestrian moving into the lane, only the visible arc is
      // sampled. Apply the configured lateral prediction uncertainty while
      // approaching. Never extend the far observation trigger into a stop
      // zone, or delay release on the departing side.
      const double approach_uncertainty=inbound && y*vy<0. &&
          gap<=stop_distance+margin+speed*options.crossing_horizon ?
          options.uncertainty : 0.;
      const double side=.5*width+margin+approach_uncertainty;
      // Once stopped, verify the whole restart corridor is empty now. A
      // crossing may decelerate just before the last return clears the lane.
      const double restart=waiting_ ? speed*options.crossing_horizon : 0.;
      if (inside(x-.5*length-margin-stop_distance-restart,vx-(waiting_ ? 0. : speed)) &&
          inside(-x-.5*length-margin,-vx) &&
          inside(y-side,vy) && inside(-y-side,-vy)) conflict_=true;
    }
    // History and uncertain swept rings from this crossing must not keep a
    // clear path blocked. Other clusters and all static returns remain.
    std::fill(skip.begin()+flow.buffer_begin,skip.begin()+flow.buffer_end,true);
  }
  if (!close_blocker) paused_since_=-1.;
  route_points_.resize(2,p.route_points.cols()-std::count(skip.begin(),skip.end(),true)+swept.size());
  int j=0;
  for (int i=0;i<p.route_points.cols();++i)
    if (!skip[i]) route_points_.col(j++)=p.route_points.col(i);
  for (const auto& point:swept) route_points_.col(j++)=point;
  const double dt=stamp-last_stamp_;
  if (dt<0. || dt>.4) clear_frames_=0;
  if (conflict_) {
    waiting_=true;clear_frames_=0;
  } else if (waiting_ && dt>1e-7) {
    if (p.velocities.cols()==0) clear_frames_=0;
    else if (++clear_frames_>=options.release_frames) waiting_=false;
  }
  last_stamp_=stamp;
}
} // namespace neupan
