#pragma once

#include "neupan/types.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace neupan {

// A health check for signed sensor observations, never a command generator.
// Small, brief gear-6 reversal/overshoot is observable without discarding the
// sample; sustained or large excursions remain faults. Raw ROS data is intact.
class ExecutionFeedback {
 public:
  struct Options {
    double linear_tolerance=.003, angular_tolerance=.02;
    double transient_linear=.05, transient_seconds=.3, excursion_distance=.01;
    double median_seconds=.08;
  };
  ExecutionFeedback() = default;
  void configure(const Vec2& maximum, const Options& options) {
    if (!maximum.allFinite() || (maximum.array()<=0.).any() ||
        !std::isfinite(options.linear_tolerance) || options.linear_tolerance<0. ||
        !std::isfinite(options.angular_tolerance) || options.angular_tolerance<0. ||
        !std::isfinite(options.transient_linear) || options.transient_linear<options.linear_tolerance ||
        options.transient_linear>.1 || !std::isfinite(options.transient_seconds) ||
        options.transient_seconds<=0. || options.transient_seconds>.5 ||
        !std::isfinite(options.excursion_distance) || options.excursion_distance<=0. ||
        options.excursion_distance>.02 || !std::isfinite(options.median_seconds) ||
        options.median_seconds<0. || options.median_seconds>.2)
      throw std::invalid_argument("invalid execution feedback policy");
    maximum_=maximum;options_=options;
  }
  bool observe(const Vec3& raw, double stamp) {
    if (!std::isfinite(stamp) || !raw.allFinite()) return fail("non_finite_feedback");
    if (have_stamp_ && stamp<=stamp_) return false;
    const double dt=have_stamp_ ? std::max(0.,stamp-stamp_) : 0.;
    stamp_=stamp;have_stamp_=true;raw_=Vec2(raw(0),raw(2));
    if (std::abs(raw(1))>options_.linear_tolerance+1e-6) return fail("unexpected_lateral_motion");
    if (raw(0)<-options_.transient_linear || raw(0)>maximum_(0)+options_.transient_linear ||
        std::abs(raw(2))>maximum_(1)+options_.angular_tolerance+1e-6)
      return fail("large_execution_excursion");
    const int sign=raw(0)<-options_.linear_tolerance-1e-6 ? -1 :
        raw(0)>maximum_(0)+options_.linear_tolerance+1e-6 ? 1 : 0;
    transient_=sign!=0;
    if (!sign) {excursion_sign_=0;excursion_since_=stamp;distance_=0.;}
    else {
      if (sign!=excursion_sign_) {excursion_sign_=sign;excursion_since_=stamp;distance_=0.;}
      const double excess=sign<0 ? -raw(0) : raw(0)-maximum_(0);
      distance_+=excess*std::min(dt,options_.transient_seconds);
      if (stamp-excursion_since_>=options_.transient_seconds || distance_>options_.excursion_distance)
        return fail(sign<0 ? "persistent_reverse_motion" : "persistent_overspeed");
      ++transient_samples_;
    }
    if (!reason_.empty()) samples_.clear();
    reason_.clear();
    samples_.emplace_back(stamp,raw_);
    while (samples_.size()>1 && samples_.front().first<stamp-options_.median_seconds)
      samples_.pop_front();
    while (samples_.size()>32) samples_.pop_front();
    for (int axis=0;axis<2;++axis) {
      std::vector<double> values;
      for (const auto& sample:samples_) values.push_back(sample.second(axis));
      const auto n=values.size()/2;
      std::nth_element(values.begin(),values.begin()+n,values.end());
      filtered_(axis)=values[n];
    }
    return true;
  }
  const Vec2& raw() const { return raw_; }
  const Vec2& filtered() const { return filtered_; }
  const std::string& reason() const { return reason_; }
  bool transient() const { return transient_; }
  size_t transientSamples() const { return transient_samples_; }
 private:
  bool fail(const char* reason) {reason_=reason;samples_.clear();return false;}
  Options options_;
  Vec2 maximum_{.3,2.},raw_=Vec2::Zero(),filtered_=Vec2::Zero();
  bool have_stamp_=false,transient_=false;
  double stamp_=0.,excursion_since_=0.,distance_=0.;
  int excursion_sign_=0;
  size_t transient_samples_=0;
  std::string reason_;
  std::deque<std::pair<double,Vec2>> samples_;
};
}  // namespace neupan
