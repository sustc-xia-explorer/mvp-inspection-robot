// SPDX-License-Identifier: GPL-3.0-or-later
#include "neupan/dynamic_prediction.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <stdexcept>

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
} // namespace
const DynamicPrediction::Output& DynamicPrediction::update(const Mat2X& points,double stamp) {
  if (std::abs(stamp-last_stamp_)<1e-7) {
    // A malformed retransmission may change the point count without advancing
    // time. Keep its measured geometry, but never fabricate a velocity or
    // reuse a differently sized velocity matrix in PAN.
    if (points.cols()!=last_points_.cols() || !points.isApprox(last_points_,1e-10)) {
      output_.velocities=Mat2X::Zero(2,points.cols());output_.route_points=points;
      output_.moving_centers.clear();output_.flows.clear();output_.moving_tracks=0;
    }
    return output_;
  }
  if (!std::isfinite(stamp)) throw std::invalid_argument("invalid obstacle timestamp");
  if (stamp<last_stamp_ || (last_stamp_>=0. && stamp-last_stamp_>.4)) reset();
  last_stamp_=stamp;
  last_points_=points;
  output_.velocities=Mat2X::Zero(2,points.cols());output_.moving_tracks=0;
  output_.moving_centers.clear();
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
    if (component.size()<4) continue;
    Mat2X component_points(2,component.size());
    for (size_t n=0;n<component.size();++n) component_points.col(n)=points.col(component[n]);
    Vec2 center=Vec2::Zero();
    for (int n:component) center+=points.col(n);
    center/=double(component.size());
    double extent=0.;for (int n:component) extent=std::max(extent,(points.col(n)-center).norm());
    // Connected walls and large static surfaces are not pedestrian tracks.
    if (extent>options_.max_cluster_radius) continue;
    int best=-1;double distance=std::numeric_limits<double>::infinity();
    for (size_t i=0;i<tracks_.size();++i) if (!matched[i]) {
      const auto& t=tracks_[i];const double dt=stamp-t.last_seen;
      const double d=(center-t.center-t.velocity*dt).norm();
      if (d<.2+options_.max_speed*dt && d<distance) {distance=d;best=int(i);}
    }
    if (best<0) {
      if (tracks_.size()>=32) continue;
      Track t;t.center=center;t.last_seen=stamp;t.history.emplace_back(stamp,center);
      t.observed_points=component_points;
      if (options_.stationary_confirm>0.) t.surfaces.emplace_back(stamp,component_points);
      tracks_.push_back(t);matched.push_back(true);
      continue;
    }
    matched[best]=true;auto& track=tracks_[best];
    const double dt=stamp-track.last_seen;
    Vec2 measured=(center-track.center)/std::max(dt,1e-3);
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
      const bool translated=coherent && shifted;
      track.slow_samples=translated ? track.slow_samples+1 : 0;
      if ((rapid && shifted) || track.slow_samples>=options_.confirmation_frames) {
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
      if (!track.observed_motion) continue;
      if (track.stationary) {
        // A former mover still occupies space. Route planning sees its actual
        // returns immediately, without the old crossing history or forecast.
        const int n=int(points.cols()+extra.size());
        output_.flows.push_back({Vec2::Zero(),track.direction,std::move(component),n,n,true,stamp-track.stationary_since});
        continue;
      }
    } else if (stamp>track.moving_until) continue;
    ++output_.moving_tracks;
    output_.moving_centers.push_back(center);
    for (int n:component) output_.velocities.col(n)=track.velocity;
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
  output_.route_points.conservativeResize(2,points.cols()+extra.size());
  for (size_t i=0;i<extra.size();++i) output_.route_points.col(points.cols()+i)=extra[i];
  return output_;
}

void CrossingGuard::update(const DynamicPrediction::Output& p,double stamp,
    const Vec3& pose,double length,double width,double margin,double speed,
    double stop_distance,const DynamicPredictionOptions& options,
    const Vec2* segment_start,const Vec2* segment_end) {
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
        }
        continue;
      }
      if (bypassing_ && (center-bypass_center_).norm()<length) bypassing_=false;
    }
    // A circular tube around a cluster double counts its visible extent on
    // the near side. For separated oncoming lanes sweep the measured surface
    // along its motion instead. Keep the full tube for head-on or merging traffic.
    const double pad=options.oncoming_side_buffer;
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
    if (observe && in_lane && gap<=options.observation_distance &&
        across) {
      if (!observing_ || gap<forward_gap_) forward_gap_=gap;
      observing_=true;
    }
    // Keep oncoming traffic in the detour search. A pedestrian who pauses
    // mid-crossing retains the last confirmed direction until the track expires.
    if (!across) continue;
    const double vx=flow.velocity.dot(forward),vy=flow.velocity.dot(left);
    for (int i:flow.returns) {
      skip[i]=true;
      const Vec2 rel=p.route_points.col(i)-pose.head<2>();
      // Intersect the occupancy intervals on both body axes. The leading
      // face includes the distance required to stop and advances at the
      // approach speed. A departing return behind the side edge leaves now.
      double enter=0.,exit=options.crossing_horizon;
      const auto inside=[&](double separation,double rate) {
        // separation + rate*t <= 0
        if (rate>1e-8) exit=std::min(exit,-separation/rate);
        else if (rate< -1e-8) enter=std::max(enter,-separation/rate);
        else if (separation>0.) return false;
        return enter<=exit;
      };
      const double x=rel.dot(forward),y=rel.dot(left);
      const double side=.5*width+margin;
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
