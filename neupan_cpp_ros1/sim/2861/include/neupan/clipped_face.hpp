// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "neupan/types.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>
#include <vector>

namespace neupan {
namespace edge_detail {
// Trim at most two edge returns from a partly visible corner. Estimate
// the line separately in both frames to avoid explaining a translating
// panel by fitting one oblique line to two disjoint scans.
struct Face {
  Vec2 center,axis;
  double lo,hi,error;
};
inline bool fit(const Mat2X& m,Face& face,double spacing,double tolerance) {
  bool valid=false;
  for (int trim=0;trim<=2 && m.cols()-trim>=5;++trim) {
    for (int first=0;first<=trim;++first) {
      const auto z=m.middleCols(first,m.cols()-trim);
      const Vec2 center=z.rowwise().mean();
      const Mat22 cov=(z.colwise()-center)*(z.colwise()-center).transpose();
      const double theta=.5*std::atan2(2.*cov(0,1),cov(0,0)-cov(1,1));
      const Vec2 axis(std::cos(theta),std::sin(theta)),normal(-axis.y(),axis.x());
      const auto pts=z.colwise()-center;
      const double err=(normal.transpose()*pts).cwiseAbs().maxCoeff();
      const double lo=(axis.transpose()*pts).minCoeff(),hi=(axis.transpose()*pts).maxCoeff();
      if (!(hi-lo>=spacing && err<=tolerance)) continue;
      if (!valid || err<face.error) face={center,axis,lo,hi,err};
      valid=true;
    }
    if (valid) break;
  }
  return valid;
}
// A split can leave only the straight part of a much larger silhouette.
// Require separate original hits along the face as well as two consecutive
// recent scans that each cover most of the surviving segment. Never use
// the centroid displacement itself as evidence of a fixed background.
using Observations = std::deque<std::pair<double,Mat2X>>;

inline bool nearerRay(const Mat2X& cloud,const Vec2& observer,int i,int step,double spacing) {
  const int j=i+step;
  if (i<0 || i>=cloud.cols() || j<0 || j>=cloud.cols()) return false;
  const Vec2 a=cloud.col(i)-observer,b=cloud.col(j)-observer;
  const double d=a.norm(),r=b.norm();
  // Angular proximity matters at the rear seam and at close-range fill points.
  return r>spacing && d>r+spacing && a.dot(b)>0. &&
         std::abs(a.x()*b.y()-a.y()*b.x())<.05*d*r;
}

// Two nearer, independently observed edges can hide a distant flat
// surface. As the observer moves, even the first and last visible parts
// of this surface may be disjoint. Require the foreground pair to stay
// in place and the consecutive strips to overlap on one measured plane.
struct Aperture {
  Vec2 left=Vec2::Zero(),right=Vec2::Zero();
  int samples=0;
  double since=0.,last=0.;
  void update(const Mat2X& cloud,const std::vector<int>& indices,const Vec2* origin,
              double stamp,double spacing,double tolerance) {
    if (!origin || !origin->allFinite() || indices.size()<6 || indices.front()<=0 ||
        indices.back()+1>=cloud.cols() || !(spacing>0. && tolerance>0.)) {
      samples=0;
      return;
    }
    if (!nearerRay(cloud,*origin,indices.front(),-1,spacing) ||
        !nearerRay(cloud,*origin,indices.back(),1,spacing)) {
      samples=0;
      return;
    }
    const Vec2 a=cloud.col(indices.front()-1),b=cloud.col(indices.back()+1);
    if ((a-b).norm()<spacing) {samples=0;return;}
    if (!samples || stamp<=last || stamp-last>.2+1.e-7 ||
        (a-left).norm()>2.*tolerance || (b-right).norm()>2.*tolerance) {
      left=a;right=b;since=stamp;samples=0;
    }
    last=stamp;
    if (samples<4) ++samples;
  }
  bool anchored(const Observations& h,double spacing,double tolerance) const {
    if (samples<4 || last-since<.4-1.e-7 || h.size()<4 || h.back().first!=last) return false;
    Face face{};
    if (!fit(h.back().second,face,spacing,tolerance)) return false;
    const Vec2 n(-face.axis.y(),face.axis.x());
    double lo=0.,hi=0.,widest=0.,narrowest=0.;
    bool first=true;
    for (const auto& item:h) {
      if (item.first<since) continue;
      const auto& scan=item.second;
      if (scan.cols()<6) return false;
      const auto delta=scan.colwise()-face.center;
      if ((n.transpose()*delta).cwiseAbs().maxCoeff()>tolerance) return false;
      // The angular order of the measured rays has to follow the line.
      // An isolated jump cannot act as a bridge between separate pieces.
      const double span=face.axis.dot(scan.col(scan.cols()-1)-scan.col(0));
      for (int j=1;j<scan.cols();++j) {
        const Vec2 step=scan.col(j)-scan.col(j-1);
        if (span*face.axis.dot(step)<=0. || step.squaredNorm()>spacing*spacing) return false;
      }
      const double a=(face.axis.transpose()*delta).minCoeff();
      const double b=(face.axis.transpose()*delta).maxCoeff();
      if (b-a<spacing || (!first && std::min(hi,b)-std::max(lo,a)<
                            .5*std::min(hi-lo,b-a))) return false;
      if (first) narrowest=b-a;
      first=false;
      widest=std::max(widest,b-a);narrowest=std::min(narrowest,b-a);
      lo=a;hi=b;
    }
    // A rigid interval translating along the face is not sufficient.
    return widest-narrowest>spacing;
  }
};

inline bool fixedFragment(const Observations& history,const Face& face,
                          double spacing,double tolerance) {
  if (history.size()<4 || history.back().first-history.front().first<.4) return false;
  const auto& current=history.back().second;
  const auto& original=history.front().second;
  if (current.cols()<6 || 2*original.cols()<3*current.cols()) return false;
  auto supported=[&](const Mat2X& scan,bool first) {
    if (!scan.cols()) return false;
    int count=0,distinct=0;
    double lo=face.hi,hi=face.lo;
    std::vector<bool> used(scan.cols(),false);
    for (int i=0;i<current.cols();++i) {
      Eigen::Index match;
      const Vec2 p=current.col(i);
      if ((scan.colwise()-p).colwise().squaredNorm().minCoeff(&match)>tolerance*tolerance)
        continue;
      ++count;
      if (!used[match]) {
        used[match]=true;
        ++distinct;
        const double offset=face.axis.dot(p-face.center);
        lo=std::min(lo,offset);
        hi=std::max(hi,offset);
      }
    }
    return distinct>=4 && hi-lo>=.65*spacing &&
        (first ? count*2>=current.cols() : count*4>=3*current.cols());
  };
  const int n=int(history.size());
  for (int j=n-1;j>=n-2;--j) {
    const double gap=history[j].first-history[j-1].first;
    if (!(gap>0. && gap<=.2) || !supported(history[j-1].second,false)) return false;
  }
  return supported(original,true);
}
}  // namespace edge_detail

// A new circle centre can be near an old centroid even though all
// actually measured points are farther apart than motion and a full
// clustering gap can account for. Missing scans are not a velocity cue.
inline bool disconnectedReturns(const Mat2X& prior,const Mat2X& now,double reach) {
  if (!prior.cols() || !now.cols() || !(reach>0.)) return false;
  for (int i=0;i<now.cols();++i) {
    const Vec2 p=now.col(i);
    if ((prior.colwise()-p).colwise().squaredNorm().minCoeff()<=reach*reach)
      return false;
  }
  return true;
}

// A stationary corner can exchange visible faces. Check each scan
// against the same pair of finite lines. Two perpendicular fits without
// a common intermediate observation are not sufficient evidence.
inline bool fixedCorner(const std::deque<std::pair<double,Mat2X>>& history,
                        double spacing,double tolerance) {
  if (history.size()<3 || !(tolerance>0. && spacing>0.)) return false;
  using namespace edge_detail;
  Face a{},b{};
  if (!fit(history.front().second,a,spacing,tolerance) ||
      !fit(history.back().second,b,spacing,tolerance) ||
      std::abs(a.axis.dot(b.axis))>.18) return false;
  const Vec2 n1(-a.axis.y(),a.axis.x()),n2(-b.axis.y(),b.axis.x());
  const Vec2 between=b.center-a.center;
  const double ta=between.dot(n2)/a.axis.dot(n2);
  const double tb=-between.dot(n1)/b.axis.dot(n1);
  auto end=[&](const Face& line,double t) {
    return std::min(std::abs(t-line.lo),std::abs(t-line.hi))<=2.*spacing &&
           std::abs(t)>.25*(line.hi-line.lo);
  };
  if (!end(a,ta) || !end(b,tb)) return false;
  const Vec2 vertex=a.center+ta*a.axis;
  bool supported=false;
  for (size_t j=0;j<history.size();++j) {
    const auto& points=history[j].second;
    int left=0,right=0,out=0;
    for (int i=0;i<points.cols();++i) {
      const Vec2 p=points.col(i)-vertex;
      const double ea=std::abs(p.dot(n1)),eb=std::abs(p.dot(n2));
      // The two visible rays must end at the same corner. Real points
      // on the far side cannot be explained by extending an infinite line.
      const bool on1=ea<=tolerance && std::copysign(1.,ta)*p.dot(a.axis)<=tolerance;
      const bool on2=eb<=tolerance && std::copysign(1.,tb)*p.dot(b.axis)<=tolerance;
      left+=on1 && eb>1.5*tolerance;
      right+=on2 && ea>1.5*tolerance;
      if (!on1 && !on2 && ++out>1) return false;
    }
    if (j>0 && j+1<history.size() && left>=2 && right>=2) supported=true;
  }
  return supported;
}

// A background strip seen between two nearer edges can slide along the
// wall as the observer turns. Absence of returns outside the strip by
// itself says nothing about motion. Require actual adjacent nearer rays
// and repeated, tangentially overlapping support in the world frame.
inline bool clippedFace(const Mat2X& points,const std::vector<int>& indices,
                        const Vec2& observer,const Mat2X& current,const Mat2X& old,
                        double spacing,double tolerance,
                        const edge_detail::Observations* history=nullptr) {
  if (!(tolerance>0. && spacing>0.) || current.cols()<6 || old.cols()<6 ||
      indices.size()!=size_t(current.cols()) || !observer.allFinite()) return false;
  auto nearer=[&](int index,int step) {
    return edge_detail::nearerRay(points,observer,index,step,spacing);
  };
  const bool left=nearer(indices.front(),-1),right=nearer(indices.back(),1);
  if (!left && !right) return false;
  using namespace edge_detail;
  Face a{},b{};
  if (!fit(current,a,spacing,tolerance)) return false;
  if (!fit(old,b,spacing,tolerance))
    return history && left && right && fixedFragment(*history,a,spacing,tolerance);
  if (!left || !right) {
    // A missing ray can split a distant face one return before its
    // foreground boundary. Bridge only a single measured continuation
    // on the same plane, with an actual closer ray on the other side.
    const int step=left ? 1 : -1;
    const int edge=left ? indices.back() : indices.front();
    const int lone=edge+step;
    if (lone<0 || lone>=points.cols() || !nearer(lone,step)) return false;
    const Vec2 gap=points.col(lone)-points.col(edge);
    const Vec2 ext=points.col(lone)-a.center;
    const double proj=a.axis.dot(ext);
    if (!(gap.norm()<=2.*spacing && std::abs(a.axis.x()*ext.y()-a.axis.y()*ext.x())<=tolerance &&
          (proj<a.lo || proj>a.hi))) return false;
  }
  const Vec2 shift=b.center-a.center;
  auto across=[](const Vec2& x,const Vec2& y){return x.x()*y.y()-x.y()*y.x();};
  if (std::abs(across(a.axis,b.axis))>.12 ||
      std::max(std::abs(across(a.axis,shift)),std::abs(across(b.axis,shift)))>tolerance)
    return false;
  const double offset=a.axis.dot(shift),ratio=a.axis.dot(b.axis);
  const double lo=offset+std::min(ratio*b.lo,ratio*b.hi);
  const double hi=offset+std::max(ratio*b.lo,ratio*b.hi);
  return std::abs(offset)>2.*tolerance && std::min(hi,a.hi)-std::max(lo,a.lo)>tolerance;
}
}  // namespace neupan
