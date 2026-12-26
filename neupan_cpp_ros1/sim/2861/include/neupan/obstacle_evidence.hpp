// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <unordered_map>
#include "neupan/types.hpp"

namespace neupan {

// Evidence, not an occupancy map: only returns present in THIS scan are emitted.
// History is matched in the planning frame, after the scan-time TF transform.
// A sparse, real pole survives 2-of-3 frames; a jumping isolated return does not.
// Close returns bypass confirmation so confirmation latency cannot mask a stop.
class ObstacleEvidence {
 public:
  struct Stats { size_t raw=0, spatial=0, temporal=0, protected_close=0, pending=0; };
  void configure(double length,double width,double stop,double max_speed) {
    half_length_=length/2.;half_width_=width/2.;
    // Covers the 0.3 s evidence lifetime at the configured speed, plus 2 cm.
    stop_=stop;base_protected_gap_=protected_gap_=stop+.02+max_speed*.3;
    reset();
  }
  void reset() { history_.clear();last_stamp_=-1.;stats_={}; }
  const Stats& stats() const { return stats_; }
  double protectedGap() const { return protected_gap_; }
  void setBrakingEnvelope(double distance) {
    if (std::isfinite(distance) && distance>=0.)
      protected_gap_=std::max(base_protected_gap_,stop_+.02+distance);
  }

  Mat2X update(const Mat2X& points,const Vec3& pose,double stamp,
              const std::vector<bool>& supported_3d={}, Mat2X* pending=nullptr) {
    if (stamp<last_stamp_ || stamp-last_stamp_>.35) history_.clear();
    while (!history_.empty() && stamp-history_.front().stamp>.3+1e-8) history_.pop_front();
    // Duplicate timestamps are not independent observations.
    const bool new_frame=stamp>last_stamp_+1e-7;
    Frame current{stamp,{}};
    for (int i=0;i<points.cols();++i) if (points.col(i).allFinite()) {
      auto& bucket=current.cells[cell(points.col(i))];
      if (std::none_of(bucket.begin(),bucket.end(),[&](const auto& p){return (p-points.col(i)).squaredNorm()<1e-10;}))
        bucket.push_back(points.col(i));
    }
    stats_={};stats_.raw=points.cols();
    Mat2X retained(2,points.cols());int count=0;
    if (pending) pending->resize(2,points.cols());
    const double c=std::cos(pose(2)),s=std::sin(pose(2));
    for (int i=0;i<points.cols();++i) {
      const Vec2 p=points.col(i);if (!p.allFinite()) continue;
      const Vec2 d=p-pose.head<2>();
      const double x=std::max(0.,std::abs(c*d.x()+s*d.y())-half_length_);
      const double y=std::max(0.,std::abs(-s*d.x()+c*d.y())-half_width_);
      bool keep=false;
      if (std::hypot(x,y)<=protected_gap_) {++stats_.protected_close;keep=true;}
      else if ((supported_3d.size()==static_cast<size_t>(points.cols()) && supported_3d[i]) ||
               neighbours(current,p,3)>=3) {++stats_.spatial;keep=true;}
      else {
        for (const auto& frame:history_) {
          if (stamp-frame.stamp>1e-7 && neighbours(frame,p,1)>0) {
            ++stats_.temporal;keep=true;break;
          }
        }
      }
      if (keep) retained.col(count++)=p;
      else {
        if (pending) pending->col(stats_.pending)=p;
        ++stats_.pending;
      }
    }
    if (new_frame) {
      history_.push_back(std::move(current));
      while (history_.size()>2) history_.pop_front();
      last_stamp_=stamp;
    }
    if (pending) pending->conservativeResize(2,stats_.pending);
    retained.conservativeResize(2,count);return retained;
  }
 private:
  using Key=std::pair<int,int>;
  struct Hash {
    size_t operator()(const Key& k) const {
      return std::hash<int>{}(k.first)^(std::hash<int>{}(k.second)*0x9e3779b9u);
    }
  };
  struct Frame { double stamp;std::unordered_map<Key,std::vector<Vec2>,Hash> cells; };
  static constexpr double radius_=.06;
  static Key cell(const Vec2& p) {
    return {static_cast<int>(std::floor(p.x()/radius_)),static_cast<int>(std::floor(p.y()/radius_))};
  }
  static int neighbours(const Frame& f,const Vec2& p,int needed) {
    const auto k=cell(p);int n=0;
    for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) {
      const auto it=f.cells.find({k.first+x,k.second+y});if (it==f.cells.end()) continue;
      for (const auto& q:it->second) if ((q-p).squaredNorm()<=radius_*radius_) {
        if (++n>=needed) return n;
      }
    }
    return n;
  }
  double half_length_=.2475,half_width_=.18,protected_gap_=.4,base_protected_gap_=.4,stop_=.3,last_stamp_=-1.;
  Stats stats_;
  std::deque<Frame> history_;
};
}  // namespace neupan
