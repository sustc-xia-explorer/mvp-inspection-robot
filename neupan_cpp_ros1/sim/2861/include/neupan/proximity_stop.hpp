// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cmath>

namespace neupan {
// A planning-obstacle stop is immediately zero, but is not an operator/fault
// disable. Release only on three DISTINCT, valid, solved, clear sensor frames.
// The ROS bridge owns manual enable and still latches real faults separately.
class ProximityStop {
 public:
  void hold() { active_=true;clear_frames_=0;last_stamp_=-1.; }
  bool active() const { return active_; }
  int clearFrames() const { return clear_frames_; }
  bool update(bool collision,double distance,double threshold,double hysteresis,
              double scan_stamp,bool solved) {
    if (collision) {
      active_=true;clear_frames_=0;
      if (std::isfinite(scan_stamp)) last_stamp_=scan_stamp;
      return true;
    }
    if (!active_) return false;
    // No scan is different from a fresh, empty scan (+inf clearance).
    if (!std::isfinite(scan_stamp)) {clear_frames_=0;return true;}
    const bool clear=solved && distance>=threshold+hysteresis;
    if (!clear) clear_frames_=0;
    if (scan_stamp<=last_stamp_+1e-7) {
      if (scan_stamp<last_stamp_-1e-7) {clear_frames_=0;last_stamp_=scan_stamp;}
      return true;
    }
    if (last_stamp_>=0. && scan_stamp-last_stamp_>.3+1e-7) clear_frames_=0;
    last_stamp_=scan_stamp;
    if (clear && ++clear_frames_>=3) {active_=false;clear_frames_=0;}
    return active_;
  }
 private:
  bool active_=false;
  int clear_frames_=0;
  double last_stamp_=-1.;
};
}  // namespace neupan
