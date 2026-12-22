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
};
inline thread_local std::vector<Iteration> iterations;
inline thread_local unsigned long frame = 0;
inline double elapsed(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now()-start).count();
}
}  // namespace neupan::timing
#endif
