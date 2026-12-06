#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace neupan_perception {
using Point = std::array<float, 4>;
struct GroundConfig {
  double radius = 3.0;
  double z_min = -0.12, z_max = 0.12;
  double max_slope = 0.176327;  // tan(10 degrees)
  double tolerance = 0.018;
  size_t min_inliers = 120;
  double min_span_x = 1.0, min_span_y = 0.6;
};
struct GroundPlane {
  bool valid = false;
  double a = 0., b = 0., c = 0.;  // z = a*x + b*y + c, existing base_link coordinates
  size_t inliers = 0;
  double height(double x, double y) const { return a*x + b*y + c; }
};

inline bool solve3(double m[3][4], double out[3]) {
  for (int col=0; col<3; ++col) {
    int pivot=col;
    for (int row=col+1; row<3; ++row)
      if (std::abs(m[row][col])>std::abs(m[pivot][col])) pivot=row;
    if (std::abs(m[pivot][col])<1e-10) return false;
    for (int k=col; k<4; ++k) std::swap(m[col][k],m[pivot][k]);
    const double scale=m[col][col];
    for (int k=col; k<4; ++k) m[col][k]/=scale;
    for (int row=0; row<3; ++row) if (row!=col) {
      const double f=m[row][col];
      for (int k=col; k<4; ++k) m[row][k]-=f*m[col][k];
    }
  }
  for (int i=0; i<3; ++i) out[i]=m[i][3];
  return true;
}

inline GroundPlane fitGround(const std::vector<Point>& points, const GroundConfig& cfg) {
  std::vector<const Point*> candidates;
  for (const auto& p:points)
    if (std::hypot(p[0],p[1])<=cfg.radius && p[2]>=cfg.z_min && p[2]<=cfg.z_max)
      candidates.push_back(&p);
  GroundPlane best;
  if (candidates.size()<cfg.min_inliers) return best;
  // Sample only the fit, never the output obstacle cloud. Bounded work per frame.
  std::vector<const Point*> sample;
  const size_t n=std::min<size_t>(1200,candidates.size());
  for (size_t i=0; i<n; ++i) sample.push_back(candidates[i*candidates.size()/n]);
  const auto evaluate=[&](GroundPlane& plane, double sums[3][4]) {
    size_t count=0; double xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
    for (auto p:sample) if (std::abs((*p)[2]-plane.height((*p)[0],(*p)[1]))<=cfg.tolerance) {
      const double x=(*p)[0],y=(*p)[1],z=(*p)[2];
      ++count; xmin=std::min(xmin,x);xmax=std::max(xmax,x);ymin=std::min(ymin,y);ymax=std::max(ymax,y);
      if (sums) {
        const double v[3]={x,y,1.};
        for (int i=0;i<3;++i) { for (int j=0;j<3;++j) sums[i][j]+=v[i]*v[j];sums[i][3]+=v[i]*z; }
      }
    }
    plane.inliers=count;
    plane.valid=count>=cfg.min_inliers && xmax-xmin>=cfg.min_span_x && ymax-ymin>=cfg.min_span_y;
  };
  uint32_t random=0x971ba31u;
  const auto next=[&]() { random^=random<<13;random^=random>>17;random^=random<<5;return random%sample.size(); };
  for (int iteration=0;iteration<64;++iteration) {
    const auto &p=*sample[next()],&q=*sample[next()],&r=*sample[next()];
    double m[3][4]={{p[0],p[1],1.,p[2]},{q[0],q[1],1.,q[2]},{r[0],r[1],1.,r[2]}};
    double coeff[3];if (!solve3(m,coeff)) continue;
    if (std::hypot(coeff[0],coeff[1])>cfg.max_slope || coeff[2]<cfg.z_min || coeff[2]>cfg.z_max) continue;
    GroundPlane plane;plane.a=coeff[0];plane.b=coeff[1];plane.c=coeff[2];evaluate(plane,nullptr);
    if (plane.valid && (!best.valid || plane.inliers>best.inliers)) best=plane;
  }
  if (!best.valid) return best;
  for (int iteration=0;iteration<3;++iteration) {
    double sums[3][4]={};evaluate(best,sums);
    double coeff[3];if (!best.valid || !solve3(sums,coeff)) return GroundPlane{};
    if (std::hypot(coeff[0],coeff[1])>cfg.max_slope || coeff[2]<cfg.z_min || coeff[2]>cfg.z_max) return GroundPlane{};
    best.a=coeff[0];best.b=coeff[1];best.c=coeff[2];
  }
  evaluate(best,nullptr);
  return best;
}

inline size_t removeGround(std::vector<Point>& points, const GroundPlane& plane, const GroundConfig& cfg) {
  if (!plane.valid) return 0; // Lack of ground evidence must never erase obstacles.
  const auto end=std::remove_if(points.begin(),points.end(),[&](const Point& p) {
    return std::abs(p[2]-plane.height(p[0],p[1]))<=cfg.tolerance;
  });
  const size_t count=points.end()-end;points.erase(end,points.end());return count;
}
} // namespace neupan_perception
