#pragma once
// Optional benchmark-only instrumentation. No clocks or state in normal builds.
#ifdef NEUPAN_STAGE_TIMING
#include <chrono>
#include <vector>
namespace neupan::timing {
using Clock = std::chrono::steady_clock;
struct Iteration {
  double flow = 0., dune = 0., coefficients = 0., optimization = 0., osqp = 0.;
  int status = -1;
  // Observation only. These quantities never feed a subsequent solve.
  bool slow = false;
  int first_speed_row=-1, first_obstacle_row=-1;
  double requested_speed = 0., speed_dual = 0., along_obstacles = 0.;
};
struct SideFit { std::size_t id; double x,y,r; };
inline thread_local std::vector<SideFit> side_fits;
inline thread_local std::vector<Iteration> iterations;
inline thread_local unsigned long frame = 0;
inline double elapsed(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now()-start).count();
}
}  // namespace neupan::timing
#endif
