// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <array>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace neupan_perception {
// Keep the original cloud intact. Annotate immediate 3-D support BEFORE scan
// projection, where a thin vertical object may collapse to a single laser bin.
inline std::vector<bool> spatialSupport(const std::vector<std::array<float,4>>& points) {
  struct Hash { size_t operator()(const std::array<int,3>& k) const {
    return std::hash<int>{}(k[0])^(std::hash<int>{}(k[1])*0x9e3779b9u)^
           (std::hash<int>{}(k[2])*0x85ebca6bu);
  }};
  constexpr double radius=.06;
  const auto key=[](const auto& p) {return std::array<int,3>{
      static_cast<int>(std::floor(p[0]/radius)),static_cast<int>(std::floor(p[1]/radius)),
      static_cast<int>(std::floor(p[2]/radius))};};
  std::unordered_map<std::array<int,3>,std::vector<size_t>,Hash> cells;
  for (size_t i=0;i<points.size();++i) cells[key(points[i])].push_back(i);
  std::vector<bool> result(points.size(),false);
  for (size_t i=0;i<points.size();++i) {
    const auto k=key(points[i]);int count=0;
    for (int x=-1;x<=1 && count<2;++x) for (int y=-1;y<=1 && count<2;++y)
      for (int z=-1;z<=1 && count<2;++z) {
        const auto it=cells.find({k[0]+x,k[1]+y,k[2]+z});if (it==cells.end()) continue;
        for (auto j:it->second) {
          double d2=0.;for (int a=0;a<3;++a) d2+=std::pow(points[i][a]-points[j][a],2);
          // Duplicated packets/points do not supply independent spatial support.
          if (j!=i && d2>1e-10 && d2<=radius*radius && ++count>=2) break;
        }
      }
    result[i]=count>=2;
  }
  return result;
}
}  // namespace neupan_perception
