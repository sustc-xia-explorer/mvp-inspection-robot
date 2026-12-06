#include "../src/near_ground_filter.hpp"
#include <cassert>
#include <iostream>
using namespace neupan_perception;
int main() {
  const GroundConfig cfg;
  std::vector<Point> points;
  // Floor at +5 cm in the existing TF, with small tilt and deterministic noise.
  for (int i=0;i<45;++i) for (int j=0;j<35;++j) {
    float x=.35f+i*.05f,y=-.85f+j*.05f;
    points.push_back({x,y,float(.05+.003*x-.002*y+.003*std::sin(i*3+j)),0});
  }
  const auto floor_count=points.size();
  std::vector<Point> obstacles;
  for (int i=0;i<120;++i) {
    float x=.35f+i*.006f,y=.01f;
    obstacles.push_back({x,y,float(.05+.003*x-.002*y+.04),1}); // 4 cm above floor
  }
  points.insert(points.end(),obstacles.begin(),obstacles.end());
  for (int i=0;i<100;++i) points.push_back({.5f,.5f,.25f+i*.01f,2});
  const auto plane=fitGround(points,cfg);assert(plane.valid);
  assert(std::abs(plane.c-.05)<.002 && std::abs(plane.a-.003)<.002 && std::abs(plane.b+.002)<.002);
  assert(removeGround(points,plane,cfg)==floor_count);
  assert(points.size()==obstacles.size()+100);
  // A small low object or one scan line alone must not be declared a floor.
  std::vector<Point> small;
  for (int i=0;i<250;++i) small.push_back({.4f+i*.0001f,.02f,.04f,0});
  const auto absent=fitGround(small,cfg);assert(!absent.valid);
  assert(removeGround(small,absent,cfg)==0 && small.size()==250);
  std::cout<<"PASS: offset/tilted floor removed, 4 cm obstacles retained, insufficient ground keeps points\n";
}
