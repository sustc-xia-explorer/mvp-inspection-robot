// SPDX-License-Identifier: GPL-3.0-or-later
#include "neupan/dynamic_prediction.hpp"
#include "neupan/clipped_face.hpp"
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
// With a short visible arc the fitted radius and centre can change
// together. Check the measured surface, using the original scan times
// of the velocity baseline, before accepting that *first* motion cue.
bool sharedArc(const Mat2X& old,const Vec2& before,const Mat2X& current,
               const Vec2& now,double radius,double tolerance) {
  if (old.cols()<4 || current.cols()<4 || !(tolerance>0.)) return false;
  const double previous=(old.colwise()-before).colwise().norm().mean();
  const double drift=std::abs(previous-radius);
  if (drift<tolerance || drift<.5*(now-before).norm()) return false;
  auto support=[&](const Mat2X& hits,const Vec2& center,double r) {
    int count=0;
    for (int i=0;i<hits.cols();++i)
      count+=std::abs((hits.col(i)-center).norm()-r)<=tolerance;
    return 4*count>=3*hits.cols();
  };
  return support(old,now,radius) && support(current,before,previous);
}
} // namespace
const DynamicPrediction::Output& DynamicPrediction::update(const Mat2X& points,double stamp,const Vec2* observer) {
  if (std::abs(stamp-last_stamp_)<1e-7) {
    // A malformed retransmission may change the point count without advancing
    // time. Keep its measured geometry, but never fabricate a velocity or
    // reuse a differently sized velocity matrix in PAN.
    if (points.cols()!=last_points_.cols() || !points.isApprox(last_points_,1e-10)) {
      output_.velocities=Mat2X::Zero(2,points.cols());
      if (options_.acceleration_preview>0.) output_.speed_growth=Mat2X::Zero(2,points.cols());
      output_.moving_centers.clear();output_.occluded.clear();output_.surfaces.clear();output_.moving_tracks=0;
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
    const bool valid_arc=fitArc(component_points,options_.static_match_distance,
                                            options_.max_cluster_radius,arc_center,arc_radius,precision);
    const bool fitted=valid_arc;
    if (fitted) center=arc_center;
    int best=-1;double distance=std::numeric_limits<double>::infinity();
    for (size_t i=0;i<tracks_.size();++i) if (!matched[i]) {
      const auto& t=tracks_[i];const double dt=stamp-t.last_seen;
      const double d=(center-t.center-t.velocity*dt).norm();
      if (d<.2+options_.max_speed*dt && d<distance) {
        if (options_.surface_reacquisition && fitted && !t.observed_motion &&
            t.arc_centers.empty() && dt>options_.velocity_window+1.e-6 &&
            disconnectedReturns(t.observed_points,component_points,
              options_.max_speed*dt+radius+2.*options_.static_match_distance)) continue;
        distance=d;best=int(i);
      }
    }
    if (best<0) {
      if (tracks_.size()>=32) continue;
      Track t;t.id=++next_id_;t.center=center;t.last_seen=stamp;t.history.emplace_back(stamp,center);
      t.observed_points=component_points;
      if (options_.aperture_witness && !fitted)
        t.aperture.update(points,component,observer,stamp,radius,options_.clipped_face_tolerance);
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
    if (options_.aperture_witness && !track.observed_motion)
      track.aperture.update(points,component,fitted ? nullptr : observer,
                            stamp,radius,options_.clipped_face_tolerance);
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
            if (!fitted && surfaces.size()>=2) {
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
              if (!fitted) {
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
      // Only qualify a first motion hypothesis. A fitted arc or a
      // previously moving object must retain the original forecast.
      if (consistent && shifted && !track.observed_motion && !fitted && observer &&
          options_.clipped_face_tolerance>0. &&
          int(surfaces.size())>options_.confirmation_frames &&
          (clippedFace(points,component,*observer,track.observed_points,old,
                       radius,options_.clipped_face_tolerance,
                       options_.fragment_witness ? &surfaces : nullptr) ||
           (options_.aperture_witness &&
            track.aperture.anchored(surfaces,radius,options_.clipped_face_tolerance)) ||
           (options_.corner_witness &&
            fixedCorner(surfaces,radius,options_.clipped_face_tolerance))))
        consistent=false;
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
            if (steady && options_.arc_consistency>0. && fitted && !track.observed_motion &&
                change.norm()<options_.moving_speed*elapsed) {
              const auto sample=std::find_if(surfaces.begin(),surfaces.end(),
                  [&](const auto& x){return x.first==first->first;});
              if (sample!=surfaces.end() && sharedArc(sample->second,first->second,
                    track.observed_points,c,r,options_.arc_consistency)) steady=false;
              // A short-baseline fit can retrace an earlier noisy shift.
              // Count it only when it leaves the older centre estimate.
              // Require support for that older circle in the present scan.
              for (auto it=arcs.begin();steady && it!=first;++it) {
                if ((c-it->second).norm()>options_.arc_consistency) continue;
                const auto view=std::find_if(surfaces.begin(),surfaces.end(),
                    [&](const auto& x){return x.first==it->first;});
                if (view==surfaces.end()) continue;
                const double prior=(view->second.colwise()-it->second).colwise().norm().mean();
                const auto hits=(track.observed_points.colwise()-it->second).colwise().norm().eval();
                if (4*((hits.array()-prior).abs()<=options_.arc_consistency).count()>=
                    3*track.observed_points.cols()) steady=false;
              }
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
        if (track.last_motion>=0.) {
          const double age=track.flow_stamp<0. ? 0. : stamp-track.flow_stamp;
          if (track.flow_stamp<0.) track.mean_flow=flow;
          const Vec2 residual=flow-track.mean_flow;
          track.mean_flow+=(-std::expm1(-age/.56))*residual;
          track.innovation*=std::exp(-age/1.25);
          if (residual.squaredNorm()>track.innovation.squaredNorm()) track.innovation=residual;
          track.flow_stamp=stamp;
        }
        output_.surfaces.push_back({center,flow,arc_radius,quiet,track.last_motion>=0.,
                                    growth,track.velocity,track.id,track.innovation,
                                    stamp-track.history.front().first,
                                    flow-track.mean_flow});
      }
      if (!track.observed_motion) continue;
      if (track.stationary) continue;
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
  return output_;
}

} // namespace neupan
