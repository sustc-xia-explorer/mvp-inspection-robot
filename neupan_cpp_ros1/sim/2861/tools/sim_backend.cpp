// Line protocol for deterministic closed-loop regression without ROS.
// STEP/APPLIED use public planner actions: diff [v,w], omni WORLD [vx,vy].
#include "neupan/neupan_planner.hpp"
#include "neupan/proximity_stop.hpp"
#include "neupan/held_departure.hpp"
#include "neupan/rear_motion.hpp"
#include "neupan/stage_timing.hpp"
#ifdef NEUPAN_STAGE_TIMING
#include "frame_trace.hpp"
#endif
#include "neupan/mlp.hpp"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
// Simulate the recoverable proximity channel of the ROS dual-Ackermann
// bridge. Only measured STEP clients provide a sensor clock. A control
// tick, a new path or a history reset alone cannot certify free space.
struct ScanGuard {
  neupan::ProximityStop stop;
  neupan::HeldDeparture departure;
  static constexpr double release_margin=.04;
  double stamp=0.;
  bool fresh=false;
  bool measured=false,trigger=false;
  double clock=0.;
  std::optional<double> interval,age;

  neupan::HeldDeparture* begin(double limit) {
    constexpr double max_age=.3;
    fresh=interval && age && *interval<=max_age && *age<=max_age;
    clock+=interval.value_or(0.);
    stamp=fresh ? clock-*age : std::numeric_limits<double>::quiet_NaN();
    age.reset();
    interval.reset();
    return departure.begin(stop.active(),stamp,limit,limit+release_margin) ? &departure : nullptr;
  }
  void apply(neupan::NeuPANPlanner& planner, neupan::NeuPANPlanner::Info& info,
             const neupan::Vec3& pose,const neupan::Mat2X& points,neupan::Vec2& action) {
    const auto& config=planner.config();
    const double limit=config.collision_threshold;
    trigger=info.stop || (info.solved && info.stop_distance<=limit);
    const bool held=stop.active();
    if (!held && !trigger) return;
    if (held) departure.end();
    double gap=info.stop_distance;
    if (held && info.rear_separating_points>0) {
      // During braking, a receding rear return may be exempt from the
      // moving trigger. It still counts when certifying 360-degree clearance.
      const auto measured_gap=neupan::motionClearance(pose,points,nullptr,neupan::Vec(),
          neupan::Vec2::Zero(),neupan::Vec2::Zero(),config.length,config.width,
          limit,0.,0.,false);
      gap=std::min(gap,measured_gap.stop_distance);
    }
    if (!stop.update(trigger,gap,limit,release_margin,stamp,info.solved)) {
      info.local_avoidance_reason="proximity_cleared";
      return; // use only this frame's freshly solved and rate-limited command
    }
    // Keep the ordinary stop latch until its 3 clear scans. Until then
    // only a per-tick verified, bounded outward command may pass.
    if (held && departure.permitted) return;
    info.stop=true;
    info.motion_phase="proximity_stop_wait";
    info.local_avoidance_reason=trigger ? "proximity_stop" :
        !fresh ? "proximity_scan_missing" : !info.solved ? "proximity_no_solution" :
        gap<limit+release_margin ? "proximity_near" : "proximity_confirming";
    action.setZero();
    planner.resetCommandHistory();
  }
};
}  // namespace

int main(int argc, char** argv) {
  const bool extended=argc==4 && std::string(argv[3])=="--extended-diagnostics";
  if ((argc != 3 && argc != 4) || (argc==4 && !extended)) {
    std::cerr << "usage: neupan_sim_backend config.yaml model.bin [--extended-diagnostics]\n";
    return 2;
  }
  try {
    auto planner = neupan::NeuPANPlanner::fromYaml(argv[1], argv[2]);
    const auto mlp = neupan::MLP::load(argv[2]);
    std::cout << std::setprecision(17);
    std::string command;
    neupan::NeuPANPlanner::Info last_info;
    ScanGuard guard;
    while (std::cin >> command) {
      if (command == "MLP") {
        int n;
        if (!(std::cin >> n) || n < 1 || n > 100000)
          throw std::runtime_error("bad MLP point count");
        neupan::MatF points(2, n);
        for (int i = 0; i < n; ++i)
          if (!(std::cin >> points(0, i) >> points(1, i)))
            throw std::runtime_error("bad MLP point");
        const auto output = mlp.forward(points);
        std::cout << "MLP " << output.rows() << ' ' << output.cols();
        for (int col = 0; col < output.cols(); ++col)
          for (int row = 0; row < output.rows(); ++row)
            std::cout << ' ' << output(row, col);
        std::cout << '\n' << std::flush;
      } else if (command == "PATH" || command == "REPATH") {
        guard.departure.reset();
        neupan::Vec3 replacement_state = neupan::Vec3::Zero();
        if (command == "REPATH" && !(std::cin >> replacement_state(0) >> replacement_state(1) >> replacement_state(2)))
          throw std::runtime_error("bad replacement state");
        int n;
        if (!(std::cin >> n) || n < 2 || n > 100000)
          throw std::runtime_error("invalid path count");
        std::vector<neupan::InitialPath::PathPoint> path;
        for (int i = 0; i < n; ++i) {
          double x, y, yaw;
          if (!(std::cin >> x >> y >> yaw)) throw std::runtime_error("bad path");
          path.emplace_back(x, y, yaw, 1.0);
        }
        if (command == "REPATH") planner.replaceInitialPath(std::move(path),replacement_state);
        else {
          planner.setInitialPath(std::move(path));
          planner.reset();
        }
        std::cout << "READY\n" << std::flush;
      } else if (command == "COVERAGE") {
        int known;if (!(std::cin>>known) || (known!=0 && known!=1)) throw std::runtime_error("bad rotation coverage");
        planner.setRotationClearanceKnown(known!=0);
        std::cout << "ACK\n" << std::flush;
      } else if (command == "APPLIED") {
        neupan::Vec2 u;
        if (!(std::cin >> u(0) >> u(1))) throw std::runtime_error("bad applied command");
        planner.setAppliedCommand(u);
        std::cout << "ACK\n" << std::flush;
      } else if (command == "MEASURED") {
        neupan::Vec2 motion;double interval;
        if (!(std::cin>>motion(0)>>motion(1)>>interval))
          throw std::runtime_error("bad measured motion");
        planner.setCommandInterval(interval);
        planner.setMeasuredMotion(motion);
        guard.measured=true;
        guard.interval=interval;
        std::cout<<"ACK\n"<<std::flush;
      } else if (command == "SCAN_AGE") {
        double age;
        if (!(std::cin>>age) || !std::isfinite(age) || age<0.) throw std::runtime_error("bad scan age");
        planner.setScanAge(age);
        guard.age=age;
        std::cout<<"ACK\n"<<std::flush;
      } else if (command == "RESET_HISTORY") {
        guard.departure.reset();
        planner.resetCommandHistory();
        std::cout<<"ACK\n"<<std::flush;
      } else if (command == "PLAN") {
        // Optional telemetry, kept out of the timed planning call.
        const auto& plan=last_info.opt_s;
        std::cout<<'[';
        for (int i=0;last_info.solved && i<plan.cols();++i) {
          if (i) std::cout<<',';
          std::cout<<'['<<plan(0,i)<<','<<plan(1,i)<<','<<plan(2,i)<<']';
        }
        std::cout<<"]\n"<<std::flush;
      } else if (command == "STATUS") {
        const auto& info=last_info;
        std::cout<<"{\"reason\":"<<std::quoted(info.local_avoidance_reason)
                 <<",\"proximity_trigger\":"<<guard.trigger
                 <<",\"proximity_stop\":"<<(guard.stop.active() && !guard.departure.permitted)
                 <<",\"proximity_departure\":"<<guard.departure.permitted
                 <<",\"proximity_departure_reason\":"<<std::quoted(guard.departure.reason)
                 <<",\"proximity_departure_frames\":"<<guard.departure.count
                 <<",\"proximity_dip_m\":"<<guard.departure.max_dip
                 <<",\"proximity_clear_frames\":"<<guard.stop.clearFrames()
                 <<",\"goal_speed_cap\":"<<info.goal_speed_cap
                 <<",\"planning_pose\":["<<info.planning_pose.x()<<','<<info.planning_pose.y()
                 <<','<<info.planning_pose.z()<<']'
                 <<",\"dynamic_tracks\":"<<info.dynamic_tracks
                 <<",\"observing\":"<<info.observing
                 <<",\"oncoming\":"<<info.oncoming
                 <<",\"observation_gap\":"<<info.observation_gap
                 <<",\"approach_cap\":"<<info.approach_cap
                 <<",\"nrmp_primary\":"<<planner.config().dynamic_avoidance.nrmp_primary
                 <<",\"solved_zero_seconds\":"<<info.solved_zero_seconds
                 <<",\"control_interval_s\":"<<info.control_interval_s
                 <<",\"feedback_grid_samples\":"<<info.feedback_grid_samples
                 <<",\"steering_estimate_valid\":"<<info.steering_estimate_valid
                 <<",\"steering_estimate_held\":"<<info.steering_estimate_held
                 <<",\"steering_aligning\":"<<info.steering_aligning
                 <<",\"steering_synced\":"<<info.steering_synced
                 <<",\"steering_rolling_sync\":"<<info.steering_rolling_sync
                 <<",\"steering_angles_rad\":["<<info.steering_angles.x()<<','<<info.steering_angles.y()<<']'
                 <<",\"steering_band\":["<<info.steering_band.x()<<','<<info.steering_band.y()<<']'
                 <<",\"seed_heading\":"<<info.seed_heading
                 <<",\"prediction_steps\":"<<info.opt_u.cols()
                 <<",\"terminal_v\":"<<(info.opt_u.cols() ? info.opt_u(0,info.opt_u.cols()-1) : 0.)
                 <<",\"planned_min_v\":"<<(info.opt_u.cols() ? info.opt_u.row(0).minCoeff() : 0.)
                 <<",\"bypassing\":"<<info.bypassing
                 <<",\"dynamic_route_points\":"<<info.dynamic_route_points
                 <<",\"strategy\":"<<std::quoted(info.local_avoidance_strategy)
                 <<",\"search_attempts\":"<<info.local_search_attempts
                 <<",\"expanded\":"<<info.local_search_expanded
                 <<",\"bounds_rejected\":"<<info.local_search_bounds_rejected
                 <<",\"route_heading_error\":"<<info.local_route_heading_error
                 <<",\"route\":[";
        bool first=true;for (const auto& point:planner.localRoute()) {
          if (!first) std::cout<<',';first=false;
          std::cout<<'['<<point.x()<<','<<point.y()<<']';
        }
        std::cout<<"]}\n"<<std::flush;
#ifdef NEUPAN_STAGE_TIMING
      } else if (command == "TIMING") {
        // Off the measured path. Values are in ms, one row per PAN iteration.
        std::cout << '[';
        bool first = true;
        for (const auto& s : neupan::timing::iterations) {
          if (!first) std::cout << ',';
          first = false;
          std::cout << '[' << s.flow << ',' << s.dune << ',' << s.coefficients
                    << ',' << s.optimization << ',' << s.osqp << ',' << s.status << ']';
        }
        std::cout << "]\n" << std::flush;
#endif
      } else if (command == "STEP") {
        neupan::Vec3 state;
        int n;
        if (!(std::cin >> state(0) >> state(1) >> state(2) >> n) || n < 0 || n > 100000)
          throw std::runtime_error("bad state/count");
        neupan::Mat2X points(2, n);
        for (int i = 0; i < n; ++i)
          if (!(std::cin >> points(0, i) >> points(1, i)))
            throw std::runtime_error("bad obstacle point");
        neupan::NeuPANPlanner::Info info;
#ifdef NEUPAN_STAGE_TIMING
        neupan::timing::iterations.clear();
        neupan::timing::side_fits.clear();
        ++neupan::timing::frame;
#endif
        const auto begin = std::chrono::steady_clock::now();
        const bool monitored=planner.isDualAckermann() && guard.measured;
        auto action=planner.forward(state,points,info,monitored?guard.begin(planner.collisionThreshold()):nullptr);
        if (monitored)
          guard.apply(planner,info,state,points,action);
        last_info=info;
        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - begin).count();
#ifdef NEUPAN_STAGE_TIMING
        neupan::timing::traceFrame(planner, info,guard.departure);
#endif
        // Match the ROS1 wrapper's default solver_fail_grace=0.
        if (info.stop || info.arrive || (!info.solved && !info.braking)) action.setZero();
        std::cout << action(0) << ' ' << action(1) << ' ' << info.solved << ' '
                  << info.stop << ' ' << info.arrive << ' ' << info.min_distance
                  << ' ' << ms << ' ' << info.raw_action(0) << ' ' << info.raw_action(1)
                  << ' ' << info.braking;
        if (planner.isDualAckermann()) {
          int phase=info.motion_phase=="center_spin" ? 2 : info.motion_phase=="brake_before_turn" ? 1 :
              info.motion_phase=="brake_after_turn" ? 3 : info.motion_phase=="await_rolling_path" ? 4 : 0;
          std::cout<<' '<<phase<<' '<<info.heading_error<<' '<<info.rotation_clearance_known
                   <<' '<<info.solver_status<<' '<<info.jerk_boundary_recovery;
        }
        if (extended) {
          double deviation=0.;
          for (int i=0;i<info.opt_s.cols() && i<info.ref_s.cols();++i)
            deviation=std::max(deviation,(info.opt_s.col(i).head<2>()-info.ref_s.col(i).head<2>()).norm());
          std::cout<<' '<<info.local_avoidance_active<<' '<<info.local_avoidance_blocked
                   <<' '<<info.local_avoidance_replans<<' '<<deviation;
        }
        std::cout<<'\n'<<std::flush;
      } else {
        throw std::runtime_error("unknown command");
      }
    }
  } catch (const std::exception& ex) {
    std::cerr << "sim backend: " << ex.what() << '\n';
    return 1;
  }
  return 0;
}
