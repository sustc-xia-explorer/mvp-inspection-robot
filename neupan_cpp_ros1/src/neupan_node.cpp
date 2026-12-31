/*
 * neupan_cpp_ros: ROS1 Noetic wrapper for libneupan, the C++ port of NeuPAN.
 *
 * Ported from neupan_ros (https://github.com/hanruihua/neupan_ros),
 * Copyright (c) 2025 Ruihua Han <hanrh@connect.hku.hk>.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version. See <https://www.gnu.org/licenses/>.
 */

#include <ros/ros.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PolygonStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "neupan/neupan_planner.hpp"
#include "neupan/command_limiter.hpp"
#include "neupan/execution_feedback.hpp"
#include "neupan/obstacle_evidence.hpp"
#include "neupan/proximity_stop.hpp"
#include "dynamic_approach.hpp"

namespace {

double quatToYaw(const geometry_msgs::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.z * q.z + q.y * q.y));
}

geometry_msgs::Quaternion yawToQuat(double yaw) {
  geometry_msgs::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

}  // namespace

class NeuPANNode {
 public:
  NeuPANNode() : nh_(), pnh_("~"), tf_listener_(tf_buffer_) {
    std::string config_file, dune_checkpoint;
    pnh_.param<std::string>("config_file", config_file, "");
    pnh_.param<std::string>("dune_checkpoint", dune_checkpoint, "");
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("lidar_frame", lidar_frame_, "laser_link");
    pnh_.param("marker_size", marker_size_, 0.05);
    pnh_.param("marker_z", marker_z_, 0.3);
    pnh_.param("scan_angle_min", scan_angle_min_, -3.141593);
    pnh_.param("scan_angle_max", scan_angle_max_, 3.141593);
    pnh_.param("scan_range_min", scan_range_min_, 0.05);
    pnh_.param("scan_range_max", scan_range_max_, 10.0);
    pnh_.param("scan_downsample", scan_downsample_, 1);
    pnh_.param("flip_angle", flip_angle_, false);
    pnh_.param("include_initial_path_direction", include_initial_path_direction_, false);
    pnh_.param("scan_timeout", scan_timeout_, 0.5);
    pnh_.param("pose_timeout", pose_timeout_, 0.5);
    pnh_.param("external_path_timeout", external_path_timeout_, 0.0);
    pnh_.param("solver_fail_grace", solver_fail_grace_, 0);
    pnh_.param("stall_speed", stall_speed_, 0.02);
    pnh_.param("stall_timeout", stall_timeout_, 3.0);
    double rate;
    pnh_.param("control_rate", rate, 10.0);
    if (!std::isfinite(rate) || rate <= 0.0 ||
        !std::isfinite(scan_timeout_) || scan_timeout_ <= 0.0 ||
        !std::isfinite(pose_timeout_) || pose_timeout_ <= 0.0 ||
        !std::isfinite(external_path_timeout_) || external_path_timeout_ < 0.0 ||
        !std::isfinite(scan_range_min_) || !std::isfinite(scan_range_max_) ||
        scan_range_min_ < 0.0 || scan_range_max_ <= scan_range_min_ ||
        solver_fail_grace_ < 0)
      throw std::runtime_error("invalid rate, timeout, scan range or solver grace");
    last_progress_time_ = ros::Time::now();

    if (scan_downsample_ < 1)
      throw std::runtime_error("scan_downsample must be >= 1");

    if (config_file.empty())
      throw std::runtime_error("parameter 'config_file' is required");
    if (dune_checkpoint.empty())
      throw std::runtime_error(
          "parameter 'dune_checkpoint' (.bin model) is required");

    double forward_speed_limit;
    pnh_.param("forward_speed_limit",forward_speed_limit,0.0);
    pnh_.param("feedback_linear_tolerance",feedback_linear_tolerance_,0.0);
    pnh_.param("feedback_angular_tolerance",feedback_angular_tolerance_,0.0);
    if (!std::isfinite(feedback_linear_tolerance_) || feedback_linear_tolerance_<0. ||
        !std::isfinite(feedback_angular_tolerance_) || feedback_angular_tolerance_<0.)
      throw std::runtime_error("invalid feedback tolerance");
    planner_ = std::make_unique<neupan::NeuPANPlanner>(
        neupan::NeuPANPlanner::fromYaml(config_file, dune_checkpoint,forward_speed_limit));
    const auto& config=planner_->config();
    confirm_obstacles_=planner_->isDualAckermann() && config.local_avoidance.enabled;
    obstacle_evidence_.configure(config.length,config.width,config.collision_threshold,config.max_speed(0));
    if (confirm_obstacles_) {
      confirmed_points_pub_=nh_.advertise<sensor_msgs::PointCloud2>("/neupan/confirmed_obstacles",1);
      pending_points_pub_=nh_.advertise<sensor_msgs::PointCloud2>("/neupan/pending_obstacles",1);
    }
    scan_sub_ = nh_.subscribe<sensor_msgs::LaserScan>(
        "/scan", 1, &NeuPANNode::scanCallbackRos, this,
        ros::TransportHints().tcpNoDelay());
    if (confirm_obstacles_)
      support_cloud_sub_=nh_.subscribe<sensor_msgs::PointCloud2>("/neupan/obstacle_cloud",1,
          [this](const sensor_msgs::PointCloud2::ConstPtr& cloud) {
            support_clouds_.push_back(cloud);while (support_clouds_.size()>4) support_clouds_.pop_front();
          },ros::VoidConstPtr(),ros::TransportHints().tcpNoDelay());
#ifdef NEUPAN_CONFIRMATION_ONLY
    // No motion publisher, goals, bridge, control timer or optimization loop.
    if (!confirm_obstacles_) throw std::runtime_error("Selected profile disables obstacle confirmation");
    timer_=nh_.createTimer(ros::Duration(.02), &NeuPANNode::confirmationTick, this);
    ROS_INFO("Read-only obstacle confirmation, profile %s, stationary protection gap %.3f m",
             config_file.c_str(),obstacle_evidence_.protectedGap());
#else
    neupan::ExecutionFeedback::Options feedback_options;
    feedback_options.linear_tolerance=feedback_linear_tolerance_;
    feedback_options.angular_tolerance=feedback_angular_tolerance_;
    pnh_.param("feedback_transient_linear_limit",feedback_options.transient_linear,.05);
    pnh_.param("feedback_excursion_timeout",feedback_options.transient_seconds,.3);
    pnh_.param("feedback_excursion_distance",feedback_options.excursion_distance,.01);
    feedback_policy_.configure(planner_->config().max_speed,feedback_options);

    vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/neupan_cmd_vel", 1);
    plan_pub_ = nh_.advertise<nav_msgs::Path>("/neupan_plan", 1);
    ref_state_pub_ = nh_.advertise<nav_msgs::Path>("/neupan_ref_state", 1);
    ref_path_pub_ = nh_.advertise<nav_msgs::Path>("/neupan_initial_path", 1);
    local_route_pub_ = nh_.advertise<nav_msgs::Path>("/neupan_local_route", 1);
    if (config.dynamic_avoidance.enabled) {
      forecast_pub_=nh_.advertise<visualization_msgs::MarkerArray>("/neupan/dynamic_prediction",1);
      motion_observer_=std::make_unique<neupan::DynamicPrediction>(config.dynamic_avoidance);
      pnh_.param("dynamic_approach_speed",adapt_speed_,false);
      if (config.dynamic_avoidance.nrmp_primary && adapt_speed_) {
        ROS_WARN("nrmp_primary disables dynamic_approach_speed");
        adapt_speed_=false;
      }
    }
    dune_markers_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/dune_point_markers", 1);
    nrmp_markers_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/nrmp_point_markers", 1);
    robot_marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/robot_marker", 1);
    footprint_pub_=nh_.advertise<geometry_msgs::PolygonStamped>("/neupan/footprint",1);
    status_pub_=nh_.advertise<visualization_msgs::Marker>("/neupan/avoidance_status",1);
    arrive_pub_ = nh_.advertise<std_msgs::Bool>("/neupan_arrive", 1);
    diag_pub_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/neupan_diagnostics", 1);
    path_sub_ = nh_.subscribe("/initial_path", 1, &NeuPANNode::pathCallbackRos, this);
    if (external_path_timeout_ == 0.0) {
      waypoints_sub_ = nh_.subscribe("/neupan_waypoints", 1, &NeuPANNode::waypointsCallbackRos, this);
      goal_sub_ = nh_.subscribe("/neupan_goal", 1, &NeuPANNode::goalCallbackRos, this);
    }
    emergency_pub_ = nh_.advertise<std_msgs::Bool>("/neupan_emergency_stop", 1, true);
    std::string proximity_topic,capability_topic;
    pnh_.param<std::string>("proximity_stop_topic",proximity_topic,"");
    pnh_.param<std::string>("proximity_capability_topic",capability_topic,"");
    if (proximity_topic.empty()!=capability_topic.empty())
      throw std::runtime_error("proximity stop requires both command and bridge capability topics");
    proximity_configured_=planner_->isDualAckermann() && !proximity_topic.empty();
    if (proximity_configured_) {
      proximity_pub_=nh_.advertise<std_msgs::Bool>(proximity_topic,1,true);
      proximity_cap_sub_=nh_.subscribe<std_msgs::Bool>(capability_topic,1,
          [this](const std_msgs::Bool::ConstPtr& msg) {
            proximity_bridge_ready_=msg->data;proximity_cap_time_=ros::WallTime::now();
          });
    }
    std::string applied_topic;
    pnh_.param<std::string>("applied_cmd_topic", applied_topic, "");
    applied_feedback_configured_=!applied_topic.empty();
    if (!applied_topic.empty())
      applied_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(applied_topic, 1,
          &NeuPANNode::appliedCallback, this);
    std::string enabled_topic;
    pnh_.param<std::string>("motion_enabled_topic",enabled_topic,"");
    motion_enable_configured_=!enabled_topic.empty();
    if (motion_enable_configured_)
      motion_enabled_sub_=nh_.subscribe<std_msgs::Bool>(enabled_topic,1,
          [this](const std_msgs::Bool::ConstPtr& msg) {
            if (!motion_enable_seen_ || motion_enabled_!=msg->data)
              planner_->resetCommandHistory();
            motion_enabled_=msg->data;motion_enable_seen_=true;
            last_motion_enable_time_=ros::WallTime::now();
          });
    std::string coverage_topic;
    pnh_.param<std::string>("rotation_clearance_topic",coverage_topic,"");
    if (planner_->isDualAckermann() && !coverage_topic.empty())
      coverage_sub_=nh_.subscribe<std_msgs::Bool>(coverage_topic,1,[this](const std_msgs::Bool::ConstPtr& msg) {
        rotation_clearance_known_=msg->data;last_coverage_time_=ros::WallTime::now();
      });
    last_output_time_ = ros::WallTime::now();
    last_control_tick_ = last_output_time_;
    timer_ = nh_.createTimer(ros::Duration(1.0 / rate), &NeuPANNode::timerCallback, this);
    ROS_INFO("neupan_cpp ROS1 ready (%s, config: %s)",
             neupan::kinematicsName(planner_->robot().kinematics), config_file.c_str());
#endif
  }

  ~NeuPANNode() {
    if (vel_pub_) vel_pub_.publish(geometry_msgs::Twist());
  }

 private:
#ifdef NEUPAN_CONFIRMATION_ONLY
  void confirmationTick(const ros::TimerEvent&) {
    const auto pose=lookupPose(map_frame_,base_frame_);
    have_state_=pose.has_value();
    if (pose) {
      robot_state_=*pose;
      processPendingScans();
    }
    if (!last_scan_time_.isZero() && (!have_state_ || scanIsStale())) {
      obstacle_evidence_.reset();
      scan_seen_=false;
      obstacle_points_.resize(2,0);
      pending_points_.resize(2,0);
      // Explicitly clear both displays. Loss of data is not a clear path.
      publishEvidenceCloud(confirmed_points_pub_,obstacle_points_);
      publishEvidenceCloud(pending_points_pub_,pending_points_);
      last_scan_time_=ros::Time();
    }
  }
#endif
  void scanCallbackRos(const sensor_msgs::LaserScan::ConstPtr& msg) { scanCallback(*msg); }
  void pathCallbackRos(const nav_msgs::Path::ConstPtr& msg) { pathCallback(*msg); }
  void waypointsCallbackRos(const nav_msgs::Path::ConstPtr& msg) { waypointsCallback(*msg); }
  void goalCallbackRos(const geometry_msgs::PoseStamped::ConstPtr& msg) { goalCallback(*msg); }

  void appliedCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    if (msg->header.frame_id != base_frame_) return;
    const double age = (ros::Time::now()-msg->header.stamp).toSec();
    if (!std::isfinite(age) || age < -.1 || age > .3) return;
    neupan::Vec2 cmd(msg->twist.linear.x, msg->twist.angular.z);
    if (planner_->isDualAckermann()) {
      if (!last_applied_feedback_stamp_.isZero() && msg->header.stamp<=last_applied_feedback_stamp_) return;
      const neupan::Vec3 raw(msg->twist.linear.x,msg->twist.linear.y,msg->twist.angular.z);
      if (!feedback_policy_.observe(raw,msg->header.stamp.toSec())) {
        if (!feedback_policy_.reason().empty()) {
          ++feedback_fault_samples_;
          ROS_WARN_THROTTLE(1.,"dual Ackermann feedback fault: %s",feedback_policy_.reason().c_str());
          halt(feedback_policy_.reason().c_str());
        }
        return;
      }
      // Retain signed sensor observations. They check actual stopping and
      // faults, but do not overwrite the issued-command jerk boundary.
      latest_applied_command_=feedback_policy_.filtered();
      last_applied_feedback_stamp_=msg->header.stamp;
      return;
    }
    if (planner_->isOmni()) {
      // Feedback is a ROS body-frame Twist, while Python omni acts in world XY.
      const auto pose = lookupPose(map_frame_, base_frame_);
      if (!pose || !std::isfinite(msg->twist.angular.z) ||
          std::abs(msg->twist.angular.z) > 1e-6) return;
      cmd = neupan::bodyToWorld(
          neupan::Vec2(msg->twist.linear.x, msg->twist.linear.y), (*pose)(2));
    }
    const double interval=last_applied_feedback_stamp_.isZero() ? planner_->config().step_time :
        (msg->header.stamp-last_applied_feedback_stamp_).toSec();
    if (interval<=0.) return;
    try {
      planner_->setAppliedCommand(cmd,interval);
      last_applied_feedback_stamp_=msg->header.stamp;
    }
    catch (const std::exception& ex) { ROS_WARN_THROTTLE(1., "%s", ex.what()); }
  }

  void timerCallback(const ros::TimerEvent& event) {
    try {
      run(event.current_expected);
    } catch (const std::exception& ex) {
      halt(ex.what());
    }
  }

  std::optional<neupan::Vec3> lookupPose(const std::string& target,
                                        const std::string& source) {
    try {
      const auto tfs = tf_buffer_.lookupTransform(target, source, ros::Time(0),
                                                 ros::Duration(0.02));
      const double age = (ros::Time::now() - tfs.header.stamp).toSec();
      if (!tfs.header.stamp.isZero() && (age > pose_timeout_ || age < -0.1)) {
        ROS_WARN_THROTTLE(1.0, "robot TF is stale or from the future");
        return std::nullopt;
      }
      return neupan::Vec3(tfs.transform.translation.x,
                          tfs.transform.translation.y,
                          quatToYaw(tfs.transform.rotation));
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(1.0, "waiting for tf %s -> %s: %s",
                        target.c_str(), source.c_str(), ex.what());
      return std::nullopt;
    }
  }

  bool inMapFrame(const std::string& frame) const {
    if (frame == map_frame_) return true;
    ROS_WARN("path/goal frame '%s' must match map_frame '%s'",
             frame.c_str(), map_frame_.c_str());
    return false;
  }

  // Publishing nothing is not a stop: consumers hold the last command.
  void halt(const char* why) {
    vel_pub_.publish(geometry_msgs::Twist());
    last_output_.setZero();
    if (planner_->isDualAckermann()) planner_->resetCommandHistory();
    else planner_->setAppliedCommand(last_output_);
    last_output_time_ = ros::WallTime::now();
    std_msgs::Bool emergency;
    emergency.data = true;
    last_emergency_=true;
    emergency_pub_.publish(emergency);
    if (proximity_configured_) {
      proximity_stop_.hold();std_msgs::Bool hold;hold.data=true;proximity_pub_.publish(hold);
    }
    publishArrive(false);
    if (have_state_) publishStatus("HOLD",why,true);
    ROS_WARN_THROTTLE(1.0, "%s", why);
  }

  void run(const ros::Time& scheduled) {
    const auto started = ros::SteadyTime::now();
    const auto state = lookupPose(map_frame_, base_frame_);
    if (!state) {
      halt("no robot pose (TF map->base), holding still");
      return;
    }
    robot_state_ = *state;
    have_state_ = true;
    // Show the localized robot while waiting for a scan or a reference path.
    publishRobotMarker();

    // All scan/TF matching runs on the normal ROS callback thread. A scan
    // can precede its exact-stamp TF by a few milliseconds on real FAST-LIO.
    processPendingScans();

    if (external_path_timeout_ > 0.0 && !externalPathIsCurrent(last_external_path_)) {
      clearExternalPath();
      halt("waiting for a valid global path");
      return;
    }

    if (scanIsStale()) {
      obstacle_points_.resize(2, 0);
      obstacle_evidence_.reset();
      halt("scan is stale, obstacles unknown, holding still");
      return;
    }
    if (motion_enable_configured_ && (!motion_enable_seen_ ||
        (ros::WallTime::now()-last_motion_enable_time_).toSec()>.6)) {
      halt("motion enable state unavailable");return;
    }
    if (planner_->isDualAckermann() && !feedback_policy_.reason().empty()) {
      halt(feedback_policy_.reason().c_str());return;
    }

    auto& ipath = planner_->ipath();
    if (ipath.hasConfiguredWaypoints() && !ipath.hasPath())
      ipath.setIpathWithState(robot_state_);

    if (!ipath.hasPath()) {
      halt("waiting for neupan initial path");
      return;
    }

    publishInitialPath();

    if (obstacle_points_.cols() == 0)
      ROS_WARN_THROTTLE(
          1.0,
          "no obstacle points, only path tracking will be performed");

    const auto tick = ros::WallTime::now();
    const double command_dt = std::max(1e-6, std::min(
        (tick-(planner_->isDualAckermann() ? last_control_tick_ : last_output_time_)).toSec(),
        planner_->config().step_time));
    if (planner_->isDualAckermann()) last_control_tick_=tick;
    last_command_interval_=command_dt;
    planner_->setCommandInterval(command_dt);
    if (planner_->isDualAckermann() && applied_feedback_configured_ &&
        (last_applied_feedback_stamp_.isZero() || (ros::Time::now()-last_applied_feedback_stamp_).toSec()>.3)) {
      halt("dual Ackermann execution feedback unavailable");return;
    }
    if (planner_->isDualAckermann() && applied_feedback_configured_ &&
        last_applied_feedback_stamp_!=last_applied_used_stamp_) {
      last_feedback_interval_=last_applied_used_stamp_.isZero() ? planner_->config().step_time :
          (last_applied_feedback_stamp_-last_applied_used_stamp_).toSec();
      planner_->setMeasuredMotion(latest_applied_command_);
      last_applied_used_stamp_=last_applied_feedback_stamp_;
    }
    if (planner_->isDualAckermann()) planner_->setRotationClearanceKnown(
        rotation_clearance_known_ && (tick-last_coverage_time_).toSec()<.3);
    const bool motion_allowed=!motion_enable_configured_ || motion_enabled_;
    if (!motion_allowed) planner_->resetCommandHistory();
    neupan::NeuPANPlanner::Info info;
    // Use the public tracker on the exact same time-stamped observations.
    // Its output is read-only here and never substituted for sensor returns.
    const neupan::DynamicPrediction::Output* motion=nullptr;
    if (motion_observer_) {
      motion=&motion_observer_->update(obstacle_points_,last_scan_time_.toSec());
      if (adapt_speed_) {
        approach_.update(planner_->config(),robot_state_,obstacle_points_,motion->velocities,
                         latest_applied_command_.x(),command_dt);
        planner_->setReferenceSpeed(approach_.reference);
      }
    }
    planner_->setScanAge(std::max(0.,(ros::Time::now()-last_scan_time_).toSec()));
    const neupan::Vec2 action =
        planner_->forward(robot_state_, obstacle_points_, info);
    last_plan_ms_ = (ros::WallTime::now()-tick).toSec()*1000.;
    if (planner_->isDualAckermann())
      local_route_pub_.publish(routeToPath(planner_->localRoute()));

    if (info.arrive)
      ROS_INFO_THROTTLE(1.0,
                           "arrive at the target");
    if (info.stop)
      ROS_WARN_THROTTLE(0.5,
                           "neupan stop, min distance %.3f below threshold %.3f",
                           info.min_distance, planner_->collisionThreshold());

    geometry_msgs::Twist twist;
    const bool arriving = info.arrive || (info.braking && info.opt_s.cols() == 0);
    if (arriving) consecutive_unsolved_ = 0;
    else solverGaveUp(info);  // core supplies a bounded braking command
    neupan::Vec2 output = action;
    const bool recoverable_proximity=proximity_configured_ && proximity_bridge_ready_ &&
        !proximity_cap_time_.isZero() && (ros::WallTime::now()-proximity_cap_time_).toSec()>=0. &&
        (ros::WallTime::now()-proximity_cap_time_).toSec()<.5;
    if (proximity_configured_) {
      const auto& config=planner_->config();
      const bool hold=proximity_stop_.update(info.stop,info.min_distance,config.collision_threshold,
          config.local_avoidance.replan_margin,last_scan_time_.toSec(),info.solved);
      std_msgs::Bool request;request.data=hold;proximity_pub_.publish(request);
      if (hold) {
        output.setZero();planner_->resetCommandHistory();info.braking=true;
        info.motion_phase="proximity_stop_wait";
      }
    }
    if (!motion_allowed) {output.setZero();planner_->resetCommandHistory();}
    if (!info.stop && planner_->robot().kinematics==neupan::Kinematics::Diff) output = neupan::limitCommand(action, last_output_,
        planner_->config().max_speed, planner_->config().max_acce, command_dt);
    if (planner_->isOmni()) {
      // Keep the original polar bounds inside the core. Applying them to vx/vy
      // here would mistake the angle bound for a lateral speed bound.
      const auto body = neupan::worldToBody(output, robot_state_(2));
      twist.linear.x = body(0);
      twist.linear.y = body(1);
      twist.angular.z = 0.0;
    } else {
      twist.linear.x = output(0);
      twist.angular.z = output(1);
    }
    if (!output.allFinite()) {
      halt("non-finite planner action");
      return;
    }
    last_output_ = output;
    last_output_time_ = ros::WallTime::now();
    if (!planner_->isDualAckermann() || !applied_feedback_configured_)
      planner_->setAppliedCommand(output,command_dt);
    std_msgs::Bool emergency;
    // An older bridge has no capability heartbeat: retain the previous
    // latching emergency behavior rather than assuming it can stop instantly.
    emergency.data = info.stop && !recoverable_proximity;
    last_emergency_=emergency.data;
    emergency_pub_.publish(emergency);
    vel_pub_.publish(twist);
    // Include TF lookup, pending scans and publication. The scheduled time
    // is in ROS time, so keep it separate from the steady elapsed duration.
    const double callback_ms = (ros::SteadyTime::now() - started).toSec() * 1e3;
    const double scheduled_ms = (ros::Time::now() - scheduled).toSec() * 1e3;
    publishArrive(info.arrive && output.cwiseAbs().maxCoeff() < 1e-10);
    updateStall(twist, !motion_allowed || info.arrive || (planner_->isDualAckermann() &&
        info.motion_phase!="forward_tracking" && info.motion_phase!="local_avoidance_recovering"));
    publishDiagnostics(info, twist, callback_ms, scheduled_ms);
    if (motion && forecast_pub_.getNumSubscribers()>0)
      publishForecast(*motion,info.dynamic_tracks);

    if (info.opt_s.cols() > 0) plan_pub_.publish(matToPath(info.opt_s));
    if (info.ref_s.cols() > 0) ref_state_pub_.publish(matToPath(info.ref_s));
    publishPointMarkers(info.dune_points, dune_markers_pub_, 160, 32, 240);
    publishPointMarkers(info.nrmp_points, nrmp_markers_pub_, 255, 128, 0);
  }

  // A run of unsolved cycles means driving blind on a nominal with no avoidance.
  bool solverGaveUp(const neupan::NeuPANPlanner::Info& info) {
    if (info.solved) {
      consecutive_unsolved_ = 0;
      return false;
    }
    ++consecutive_unsolved_;
    if (consecutive_unsolved_ <= solver_fail_grace_) return false;

    ROS_WARN_THROTTLE(0.5,
                         "%d consecutive unsolved cycles (osqp status %d), stopping",
                         consecutive_unsolved_, info.solver_status);
    return true;
  }

  bool scanIsStale() const {
    if (!scan_seen_) return true;  // Require a valid scan before any motion.
    return (ros::Time::now() - last_scan_time_).toSec() > scan_timeout_;
  }

  void publishArrive(bool arrived) {
    std_msgs::Bool msg;
    msg.data = arrived;
    arrive_pub_.publish(msg);
  }

  // A low command is a symptom, not evidence that the route is obstructed.
  // A disabled actuator reporting zero can also keep the bounded first step low.
  void updateStall(const geometry_msgs::Twist& cmd, bool arrived) {
    if (last_progress_time_.isZero()) last_progress_time_ = ros::Time::now();
    const bool moving = std::hypot(cmd.linear.x, cmd.linear.y) > stall_speed_ ||
                        std::abs(cmd.angular.z) > stall_speed_;
    if (moving || arrived) {
      last_progress_time_ = ros::Time::now();
      stalled_ = false;
      return;
    }
    if ((ros::Time::now() - last_progress_time_).toSec() > stall_timeout_) {
      stalled_ = true;
      ROS_WARN_THROTTLE(2.0,
                           "low planner command for %.1f s without arriving "
                           "(speed %.4f m/s, threshold %.4f m/s); "
                           "check planner diagnostics and actuator feedback",
                           stall_timeout_, std::hypot(cmd.linear.x, cmd.linear.y),
                           stall_speed_);
    }
  }

  void publishDiagnostics(const neupan::NeuPANPlanner::Info& info,
                          const geometry_msgs::Twist& cmd, double callback_ms,
                          double scheduled_ms) {
    diagnostic_msgs::DiagnosticStatus st;
    st.name = "neupan";
    st.hardware_id = base_frame_;
    if (motion_enable_configured_ && !motion_enabled_) {
      st.level=diagnostic_msgs::DiagnosticStatus::WARN;
      st.message="waiting for bridge enable";
    } else if (info.arrive || (info.braking && info.opt_s.cols() == 0)) {
      st.level = diagnostic_msgs::DiagnosticStatus::OK;
      st.message = info.arrive ? "arrived" : "braking at goal";
    } else if (planner_->isDualAckermann() && info.motion_phase=="await_rotation_clearance") {
      st.level=diagnostic_msgs::DiagnosticStatus::WARN;
      st.message="waiting for observed rotation clearance";
    } else if (info.local_avoidance_blocked && info.solved) {
      st.level=diagnostic_msgs::DiagnosticStatus::WARN;
      st.message=info.local_avoidance_strategy=="yield" ? info.local_avoidance_reason : "no feasible local detour";
    } else if (stalled_ || consecutive_unsolved_ > solver_fail_grace_) {
      st.level = diagnostic_msgs::DiagnosticStatus::ERROR;
      st.message = stalled_ ? "stalled" : "solver failing";
    } else if (info.stop || !info.solved) {
      st.level = diagnostic_msgs::DiagnosticStatus::WARN;
      st.message = info.stop ? "stopped at collision threshold" : "unsolved";
    } else {
      st.level = diagnostic_msgs::DiagnosticStatus::OK;
      st.message = planner_->isDualAckermann() ? info.motion_phase : (info.arrive ? "arrived" : "tracking");
    }

    std::string state="tracking",reason;
    if (info.arrive) state="arrived";
    else if (motion_enable_configured_ && !motion_enabled_) state="disabled";
    else if (info.stop || info.motion_phase=="proximity_stop_wait") {
      state="waiting";reason="proximity_stop";
    } else if (!info.solved && info.opt_s.cols()>0) {
      state="solver_failure";reason=std::to_string(info.solver_status);
    } else if (info.local_avoidance_blocked) {
      state="waiting";reason=info.local_avoidance_reason;
    } else if (info.motion_phase=="await_rotation_clearance") {
      state="waiting";reason="rotation_clearance";
    } else if (stalled_) state="stalled";
    else if (info.motion_phase=="local_avoidance_recovering") state="recovering";
    else if (info.observing) state="observing";
    else if (info.bypassing) state="passing_stopped";
    else if (info.passage_speed_limit>0.) state="passage";
    else if (info.local_avoidance_active) state="detour";
    else if (info.braking) state="braking";
    publishStatus(state,reason,info.stop || state=="waiting" || st.level!=0);
    const auto kv = [&](const char* k, const std::string& v) {
      diagnostic_msgs::KeyValue e;
      e.key = k;
      e.value = v;
      st.values.push_back(e);
    };
    kv("solved", info.solved ? "true" : "false");
    kv("solver_status", std::to_string(info.solver_status));
    kv("consecutive_unsolved", std::to_string(consecutive_unsolved_));
    kv("min_distance", std::to_string(info.min_distance));
    kv("collision_threshold", std::to_string(planner_->collisionThreshold()));
    kv("obstacle_points", std::to_string(obstacle_points_.cols()));
    if (confirm_obstacles_) {
      const auto& evidence=obstacle_evidence_.stats();
      kv("obstacle_raw_points",std::to_string(evidence.raw));
      kv("obstacle_spatial_confirmed",std::to_string(evidence.spatial));
      kv("obstacle_temporal_confirmed",std::to_string(evidence.temporal));
      kv("obstacle_close_bypass",std::to_string(evidence.protected_close));
      kv("obstacle_pending",std::to_string(evidence.pending));
      kv("obstacle_confirmation_frame",map_frame_);
      kv("obstacle_immediate_gap",std::to_string(obstacle_evidence_.protectedGap()));
    }
    kv("scan_age_seconds", scan_seen_ ? std::to_string((ros::Time::now()-last_scan_time_).toSec()) : "unavailable");
    kv("pending_scan_tf", std::to_string(pending_scans_.size()));
    kv("stalled", stalled_ ? "true" : "false");
    kv("stall_speed_threshold", std::to_string(stall_speed_));
    kv("stall_timeout_seconds", std::to_string(stall_timeout_));
    kv("braking", info.braking ? "true" : "false");
    kv("emergency_stop", last_emergency_ ? "true" : "false");
    kv("planner_collision_stop",info.stop ? "true" : "false");
    kv("proximity_stop",proximity_configured_ && proximity_stop_.active() ? "true" : "false");
    kv("proximity_clear_frames",std::to_string(proximity_stop_.clearFrames()));
    kv("proximity_bridge_ready",proximity_bridge_ready_ &&
        !proximity_cap_time_.isZero() && (ros::WallTime::now()-proximity_cap_time_).toSec()>=0. &&
        (ros::WallTime::now()-proximity_cap_time_).toSec()<.5 ? "true" : "false");
    kv("local_avoidance_active", info.local_avoidance_active ? "true" : "false");
    kv("local_avoidance_blocked", info.local_avoidance_blocked ? "true" : "false");
    kv("local_avoidance_replans", std::to_string(info.local_avoidance_replans));
    kv("local_avoidance_reason",info.local_avoidance_reason);
    kv("local_avoidance_strategy",info.local_avoidance_strategy);
    kv("local_search_attempts",std::to_string(info.local_search_attempts));
    kv("local_search_expanded",std::to_string(info.local_search_expanded));
    kv("local_search_bounds_rejected",std::to_string(info.local_search_bounds_rejected));
    kv("local_route_heading_error",std::to_string(info.local_route_heading_error));
    kv("dynamic_tracks",std::to_string(info.dynamic_tracks));
    kv("dynamic_route_points",std::to_string(info.dynamic_route_points));
    kv("crossing_conflict",info.crossing_conflict ? "true" : "false");
    kv("crossing_clear_frames",std::to_string(info.crossing_clear_frames));
    kv("close_crossing_pause",info.yielding_stopped ? "true" : "false");
    kv("observing_crossing",info.observing ? "true" : "false");
    kv("passing_stopped",info.bypassing ? "true" : "false");
    kv("oncoming_separated",info.oncoming ? "true" : "false");
    kv("observation_gap_m",std::to_string(info.observation_gap));
    kv("observation_limit_mps",std::to_string(info.observation_limit));
    kv("solved_zero_seconds",std::to_string(info.solved_zero_seconds));
    kv("passage_right_offset_m",std::to_string(info.passage_offset));
    kv("passage_reference_mps",std::to_string(info.passage_speed_limit));
    kv("passage_side_clearance_m",std::to_string(info.passage_side_clearance));
    kv("passage_margin_m",std::to_string(info.passage_margin));
    kv("seed_heading",std::to_string(info.seed_heading));
    kv("nrmp_primary",planner_->config().dynamic_avoidance.nrmp_primary ? "true" : "false");
    kv("approach_reference",std::to_string(adapt_speed_ ? approach_.reference : planner_->config().ref_speed));
    kv("approach_limited",adapt_speed_ && approach_.reference+1e-6<planner_->config().ref_speed ? "true" : "false");
    kv("kinematics", neupan::kinematicsName(planner_->robot().kinematics));
    kv("max_forward_speed",std::to_string(planner_->config().max_speed(0)));
    kv("reference_speed",std::to_string(planner_->config().ref_speed));
    kv("max_yaw_rate",std::to_string(planner_->config().max_speed(1)));
    kv("motion_enabled",(!motion_enable_configured_ || motion_enabled_) ? "true" : "false");
    kv("execution_raw_v",std::to_string(feedback_policy_.raw()(0)));
    kv("execution_raw_w",std::to_string(feedback_policy_.raw()(1)));
    kv("execution_filtered_v",std::to_string(latest_applied_command_(0)));
    kv("execution_filtered_w",std::to_string(latest_applied_command_(1)));
    kv("execution_transient",feedback_policy_.transient() ? "true" : "false");
    kv("execution_transient_samples",std::to_string(feedback_policy_.transientSamples()));
    kv("execution_fault_samples",std::to_string(feedback_fault_samples_));
    kv("motion_phase",info.motion_phase);
    kv("avoidance_state",state);
    kv("stop_reason",reason);
    kv("heading_error",std::to_string(info.heading_error));
    kv("rotation_clearance_known",info.rotation_clearance_known ? "true" : "false");
    kv("jerk_boundary_recovery",info.jerk_boundary_recovery ? "true" : "false");
    kv("command_interval",std::to_string(last_command_interval_));
    kv("execution_feedback_interval",std::to_string(last_feedback_interval_));
    kv("robot_x", std::to_string(robot_state_(0)));
    kv("robot_y", std::to_string(robot_state_(1)));
    kv("robot_yaw", std::to_string(robot_state_(2)));
    kv("raw_action_frame", planner_->isOmni() ? map_frame_ : base_frame_);
    kv(planner_->isOmni() ? "raw_vx" : "raw_v", std::to_string(info.raw_action(0)));
    kv(planner_->isOmni() ? "raw_vy" : "raw_w", std::to_string(info.raw_action(1)));
    kv("cmd_v", std::to_string(cmd.linear.x));
    kv("cmd_vy", std::to_string(cmd.linear.y));
    kv("cmd_w", std::to_string(cmd.angular.z));
    kv("planner_ms", std::to_string(last_plan_ms_));
    kv("callback_to_cmd_ms", std::to_string(callback_ms));
    kv("scheduled_to_cmd_ms", std::to_string(scheduled_ms));
    kv("control_speed", std::to_string(planner_->appliedControl()(0)));
    kv("control_direction", std::to_string(planner_->appliedControl()(1)));

    diagnostic_msgs::DiagnosticArray arr;
    arr.header.stamp = ros::Time::now();
    arr.status.push_back(st);
    diag_pub_.publish(arr);
  }

  void scanCallback(const sensor_msgs::LaserScan& msg) {
    const auto now = ros::Time::now();
    const double age = (now - msg.header.stamp).toSec();
    if (msg.ranges.empty() || (!msg.header.stamp.isZero() &&
        (age > scan_timeout_ || age < -0.1)) ||
        !std::isfinite(msg.angle_min) || !std::isfinite(msg.angle_max) ||
        !std::isfinite(msg.angle_increment)) {
      scan_seen_ = false;
      pending_scans_.clear();
      return;
    }
    pending_scans_.push_back(msg);
    if (pending_scans_.size() > 8) pending_scans_.pop_front();
    processPendingScans();
  }

  void processPendingScans() {
    if (!have_state_) return;
    const auto now = ros::Time::now();
    // Discard expired data before attempting transforms. A queued scan must
    // not get a new freshness window merely because its TF arrived late.
    pending_scans_.erase(std::remove_if(pending_scans_.begin(), pending_scans_.end(),
        [&](const auto& msg) {
          if (msg.header.stamp.isZero()) return false;
          const double age=(now-msg.header.stamp).toSec();
          return age>scan_timeout_ || age<-.1 ||
                 (scan_seen_ && msg.header.stamp<last_scan_time_);
        }), pending_scans_.end());
    for (size_t n=pending_scans_.size(); n>0; --n) {
      const auto& msg=pending_scans_[n-1];
      const std::string frame=msg.header.frame_id.empty() ? lidar_frame_ : msg.header.frame_id;
      geometry_msgs::TransformStamped transform;
      try {
        transform=tf_buffer_.lookupTransform(map_frame_,frame,msg.header.stamp,ros::Duration(0.));
      } catch (const tf2::TransformException&) {
        continue;  // Keep this scan pending; retain the still-current previous scan.
      }
      consumeMatchedScan(msg,transform);
      pending_scans_.erase(pending_scans_.begin(),pending_scans_.begin()+n);
      return;
    }
    // Genuine loss of matching TF still expires through scanIsStale().
  }

  void consumeMatchedScan(const sensor_msgs::LaserScan& msg,
                          const geometry_msgs::TransformStamped& transform) {
    const auto& q = transform.transform.rotation;
    const auto& t = transform.transform.translation;
    const tf2::Transform scan_to_map(
        tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(t.x, t.y, t.z));
    last_scan_time_ = msg.header.stamp.isZero() ? ros::Time::now() : msg.header.stamp;
    planner_->setObstacleTimestamp(last_scan_time_.toSec());
    scan_seen_ = true;

    const int n = static_cast<int>(msg.ranges.size());
    std::vector<double> xs, ys;
    std::vector<bool> spatial_support;
    xs.reserve(n);
    ys.reserve(n);

    // Deriving the increment from the range divides by one beam too few.
    const double angle_inc =
        msg.angle_increment != 0.0f
            ? msg.angle_increment
            : (n > 1 ? (msg.angle_max - msg.angle_min) / (n - 1) : 0.0);
    const auto supported=supportedScanBins(msg,angle_inc);
    for (int i = 0; i < n; ++i) {
      if (i % scan_downsample_ != 0) continue;
      const double r = msg.ranges[i];
      const double angle = flip_angle_ ? msg.angle_max - i * angle_inc
                                       : msg.angle_min + i * angle_inc;
      if (std::isfinite(r) && r >= std::max(scan_range_min_, static_cast<double>(msg.range_min)) &&
          r <= std::min(scan_range_max_, static_cast<double>(msg.range_max)) &&
          angle > scan_angle_min_ && angle < scan_angle_max_) {
        xs.push_back(r * std::cos(angle));
        ys.push_back(r * std::sin(angle));
        spatial_support.push_back(supported[i]);
      }
    }

    if (xs.empty()) {
      obstacle_points_.resize(2, 0);
      pending_points_.resize(2,0);
      if (confirm_obstacles_) obstacle_evidence_.update(obstacle_points_,robot_state_,last_scan_time_.toSec());
      publishConfirmedPoints();
      return;
    }

    neupan::Mat2X pts(2, xs.size());
    for (size_t i = 0; i < xs.size(); ++i) {
      const tf2::Vector3 p = scan_to_map * tf2::Vector3(xs[i], ys[i], 0.0);
      pts(0, i) = p.x();
      pts(1, i) = p.y();
    }
    if (confirm_obstacles_) {
      const auto& config=planner_->config();
      const double speed=std::max(std::abs(latest_applied_command_(0)),std::abs(planner_->appliedControl()(0)));
      obstacle_evidence_.setBrakingEnvelope(speed*speed/(2.*config.dual.braking_acceleration)+
          speed*(config.dual.reaction_time+.3));
    }
    obstacle_points_ = confirm_obstacles_ ?
        obstacle_evidence_.update(pts,robot_state_,last_scan_time_.toSec(),spatial_support,
                                  &pending_points_)
        : std::move(pts);
    publishConfirmedPoints();
  }

  void publishEvidenceCloud(const ros::Publisher& pub, const neupan::Mat2X& points) const {
    sensor_msgs::PointCloud2 cloud;
    cloud.header.frame_id=map_frame_;
    cloud.header.stamp=last_scan_time_;
    sensor_msgs::PointCloud2Modifier fields(cloud);
    fields.setPointCloud2Fields(3,"x",1,sensor_msgs::PointField::FLOAT32,
        "y",1,sensor_msgs::PointField::FLOAT32,"z",1,sensor_msgs::PointField::FLOAT32);
    fields.resize(points.cols());
    cloud.height=1;
    cloud.width=points.cols();
    cloud.row_step=cloud.point_step*cloud.width;
    cloud.is_dense=true;
    if (points.cols()) {
      sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
      for (int i=0;i<points.cols();++i,++x,++y,++z) {
        *x=points(0,i);*y=points(1,i);*z=0.f;
      }
    }
    pub.publish(cloud);
  }

  void publishConfirmedPoints() {
    if (!confirm_obstacles_) return;
    // Exact 2-D input to PAN before DUNE decimation. Do not fabricate height.
    publishEvidenceCloud(confirmed_points_pub_,obstacle_points_);
    if (pending_points_pub_.getNumSubscribers())
      publishEvidenceCloud(pending_points_pub_,pending_points_);
  }

  std::vector<bool> supportedScanBins(const sensor_msgs::LaserScan& scan,double increment) {
    std::vector<bool> result(scan.ranges.size(),false);
    if (!confirm_obstacles_ || flip_angle_ || increment<=0.) return result;
    for (const auto& cloud:support_clouds_) {
      if (std::abs((cloud->header.stamp-scan.header.stamp).toSec())>1e-6 ||
          std::none_of(cloud->fields.begin(),cloud->fields.end(),[](const auto& f){return f.name=="support";})) continue;
      tf2::Transform to_scan=tf2::Transform::getIdentity();
      if (cloud->header.frame_id!=scan.header.frame_id) {
        try {
          const auto t=tf_buffer_.lookupTransform(scan.header.frame_id,cloud->header.frame_id,scan.header.stamp,ros::Duration(0.));
          const auto& q=t.transform.rotation;const auto& p=t.transform.translation;
          to_scan=tf2::Transform(tf2::Quaternion(q.x,q.y,q.z,q.w),tf2::Vector3(p.x,p.y,p.z));
        } catch (const tf2::TransformException&) {continue;}
      }
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z"),support(*cloud,"support");
        for (;x!=x.end();++x,++y,++z,++support) {
          if (!std::isfinite(*support) || *support<.5f || !std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
          const auto p=to_scan*tf2::Vector3(*x,*y,*z);
          const double r=std::hypot(p.x(),p.y()),angle=std::atan2(p.y(),p.x());
          const int bin=static_cast<int>(std::floor((angle-scan.angle_min)/increment));
          // Match the return's own beam/range, never a farther wall behind noise.
          for (int b=bin-1;b<=bin+1;++b)
            if (b>=0 && b<static_cast<int>(result.size()) &&
                std::abs(scan.angle_min+b*increment-angle)<=1.1*increment &&
                std::abs(scan.ranges[b]-r)<.02) result[b]=true;
        }
      } catch (const std::runtime_error&) {return result;}
      break;
    }
    return result;
  }

  // Path poses -> [x, y, theta, gear]; theta from the points gradient unless
  // include_initial_path_direction is set (as upstream).
  std::vector<neupan::InitialPath::PathPoint> pathMsgToPoints(
      const nav_msgs::Path& msg) const {
    std::vector<neupan::InitialPath::PathPoint> out;
    const size_t n = msg.poses.size();
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const auto& p = msg.poses[i].pose;
      double theta;
      if (include_initial_path_direction_) {
        theta = quatToYaw(p.orientation);
      } else if (i + 1 < n) {
        const auto& p2 = msg.poses[i + 1].pose;
        theta = std::atan2(p2.position.y - p.position.y,
                           p2.position.x - p.position.x);
      } else {
        theta = out.empty() ? quatToYaw(p.orientation) : out.back()(2);
      }
      out.emplace_back(p.position.x, p.position.y, theta, 1.0);
    }
    return out;
  }

  bool externalPathIsCurrent(const ros::Time& stamp) const {
    const double age = (ros::Time::now() - stamp).toSec();
    return !stamp.isZero() && age >= -0.1 && age <= external_path_timeout_;
  }

  void clearExternalPath() {
    last_external_path_ = ros::Time();
    if (external_path_.empty()) return;
    external_path_.clear();
    nav_msgs::Path empty;
    empty.header.frame_id = map_frame_;
    empty.header.stamp = ros::Time::now();
    ref_path_pub_.publish(empty);
    ref_state_pub_.publish(empty);
    plan_pub_.publish(empty);
  }

  void pathCallback(const nav_msgs::Path& msg) {
    const bool use_external_path = external_path_timeout_ > 0.0;
    if (!inMapFrame(msg.header.frame_id)) {
      if (use_external_path) clearExternalPath();
      return;
    }
    if (use_external_path && (!externalPathIsCurrent(msg.header.stamp) || msg.poses.size() < 2)) {
      clearExternalPath();
      return;
    }
    if (msg.poses.size() < 2) {
      ROS_WARN( "ignoring initial path with < 2 poses");
      return;
    }
    auto points = pathMsgToPoints(msg);
    if (use_external_path) {
      if (std::any_of(points.begin(), points.end(), [](const auto& p) { return !p.allFinite(); })) {
        clearExternalPath();
        return;
      }
      last_external_path_ = msg.header.stamp;
      // Repeated copies of the same path renew its validity without resetting progress.
      if (std::equal(points.begin(), points.end(), external_path_.begin(), external_path_.end(),
                     [](const auto& a, const auto& b) { return a.isApprox(b); }))
        return;
      external_path_ = points;
    }
    // Time spent waiting for mapping/a first global path is not a tracking stall.
    // The identical-path heartbeat returns above and does not reset this clock.
    last_progress_time_ = ros::Time::now();
    stalled_ = false;
    ROS_INFO_THROTTLE(1.0,
                         "initial path update from given path (%zu poses)",
                         msg.poses.size());

    // Replacing rather than resetting: a resetting replan is a cold start.
    if (planner_->ipath().hasPath() && have_state_) {
      planner_->replaceInitialPath(std::move(points), robot_state_);
    } else {
      planner_->setInitialPath(std::move(points));
      planner_->reset(false);
      resetObserver();
    }
    publishArrive(false);
  }

  void waypointsCallback(const nav_msgs::Path& msg) {
    if (!inMapFrame(msg.header.frame_id)) return;
    if (!have_state_ || msg.poses.empty()) return;
    std::vector<neupan::Vec3> wps{robot_state_};
    for (const auto& pp : pathMsgToPoints(msg)) wps.emplace_back(pp.head<3>());

    ROS_INFO_THROTTLE(1.0,
                         "initial path update from waypoints");
    planner_->setWaypoints(wps);
    planner_->reset(false);
    resetObserver();
    publishArrive(false);
  }

  void goalCallback(const geometry_msgs::PoseStamped& msg) {
    if (!inMapFrame(msg.header.frame_id)) return;
    if (!have_state_) return;
    const neupan::Vec3 goal(msg.pose.position.x, msg.pose.position.y,
                            quatToYaw(msg.pose.orientation));
    ROS_INFO( "set neupan goal: [%.2f, %.2f, %.2f]", goal(0),
                goal(1), goal(2));
    planner_->updateInitialPathFromGoal(robot_state_, goal);
    planner_->reset(false);
    resetObserver();
  }

  nav_msgs::Path matToPath(const neupan::Mat3X& states) {
    nav_msgs::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = ros::Time::now();
    for (Eigen::Index i = 0; i < states.cols(); ++i) {
      geometry_msgs::PoseStamped ps;
      ps.header.frame_id = map_frame_;
      ps.pose.position.x = states(0, i);
      ps.pose.position.y = states(1, i);
      ps.pose.orientation = yawToQuat(states(2, i));
      path.poses.push_back(ps);
    }
    return path;
  }

  nav_msgs::Path routeToPath(const std::vector<neupan::Vec2>& points) {
    nav_msgs::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = ros::Time::now();
    for (const auto& p : points) {
      geometry_msgs::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x();
      ps.pose.position.y = p.y();
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    return path;
  }

  void publishInitialPath() {
    const auto& path = planner_->ipath().initialPath();
    nav_msgs::Path msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = ros::Time::now();
    for (const auto& p : path) {
      geometry_msgs::PoseStamped ps;
      ps.header.frame_id = map_frame_;
      ps.pose.position.x = p(0);
      ps.pose.position.y = p(1);
      ps.pose.orientation = yawToQuat(p(2));
      msg.poses.push_back(ps);
    }
    ref_path_pub_.publish(msg);
  }

  void resetObserver() {
    if (motion_observer_) motion_observer_->reset();
    approach_={};
  }

  // Draw the route buffer samples and displacement of each moving surface.
  // Empty/arrived cycles clear the previous markers. Lifetime covers lost TF.
  void publishForecast(const neupan::DynamicPrediction::Output& estimate,int count) {
    using Marker=visualization_msgs::Marker;
    visualization_msgs::MarkerArray array;
    Marker m;
    m.header.frame_id=map_frame_;
    m.header.stamp=last_scan_time_;
    m.action=Marker::DELETEALL;
    array.markers.push_back(m);
    m.action=Marker::ADD;
    m.pose.orientation.w=1.;
    m.lifetime=ros::Duration(std::min(.3,scan_timeout_));
    m.color.r=.7f; m.color.g=.32f; m.color.b=1.f;
    if (!count || estimate.moving_tracks!=count) {
      forecast_pub_.publish(array);
      return;
    }
    m.ns="predicted_route_buffer"; m.type=Marker::POINTS;
    m.scale.x=m.scale.y=.025; m.color.a=.55f;
    for (int i=obstacle_points_.cols();i<estimate.route_points.cols();++i) {
      geometry_msgs::Point p;
      p.x=estimate.route_points(0,i); p.y=estimate.route_points(1,i); p.z=.04;
      m.points.push_back(p);
    }
    if (!m.points.empty()) array.markers.push_back(m);
    const auto& config=planner_->config();
    const bool primary=config.dynamic_avoidance.nrmp_primary;
    const int samples=primary ? config.receding : 4;
    const double horizon=primary ? samples*config.step_time : config.dynamic_avoidance.horizon;
    // Each moving cluster assigns the same velocity to all its returns.
    // Draw one vector anchored at a measured point for each distinct flow.
    std::vector<neupan::Vec2> drawn;
    for (int i=0;i<estimate.velocities.cols();++i) {
      const neupan::Vec2 shift=estimate.velocities.col(i)*horizon;
      if (shift.norm()<=.015 || std::any_of(drawn.begin(),drawn.end(),
          [&](const auto& prior){return prior.isApprox(shift);})) continue;
      drawn.push_back(shift);
      geometry_msgs::Point start,end;
      start.x=obstacle_points_(0,i); start.y=obstacle_points_(1,i); start.z=.36;
      end=start; end.x+=shift.x(); end.y+=shift.y();
      m.id=static_cast<int>(drawn.size());
      m.ns="predicted_displacement"; m.type=Marker::ARROW;
      m.points={start,end}; m.color.a=1.f;
      m.scale.x=.035; m.scale.y=.08; m.scale.z=std::min(.10,.4*shift.norm());
      array.markers.push_back(m);
      // Time samples on the scanned surface, from now to the route horizon.
      m.ns="prediction_samples";m.type=Marker::SPHERE_LIST;
      m.scale.x=m.scale.y=m.scale.z=.042;
      m.points.clear();
      for (int k=0;k<=samples;++k) {
        auto p=start;p.x+=shift.x()*k/samples;p.y+=shift.y()*k/samples;
        m.points.push_back(p);
      }
      array.markers.push_back(m);
    }
    forecast_pub_.publish(array);
  }

  void publishPointMarkers(
      const neupan::Mat2X& points,
      const ros::Publisher& pub,
      int r, int g, int b) {
    if (points.cols() == 0) return;
    visualization_msgs::MarkerArray arr;
    for (Eigen::Index i = 0; i < points.cols(); ++i) {
      visualization_msgs::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = ros::Time::now();
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::Marker::CUBE;
      m.scale.x = m.scale.y = m.scale.z = marker_size_;
      m.color.a = 1.0;
      m.color.r = r / 255.0f;
      m.color.g = g / 255.0f;
      m.color.b = b / 255.0f;
      m.pose.position.x = points(0, i);
      m.pose.position.y = points(1, i);
      m.pose.position.z = 0.3;
      m.pose.orientation.w = 1.0;
      m.lifetime=ros::Duration(std::min(.5,scan_timeout_));
      arr.markers.push_back(m);
    }
    pub.publish(arr);
  }

  void publishStatus(const std::string& state,const std::string& reason,bool warn) {
    if (!status_pub_.getNumSubscribers()) return;
    visualization_msgs::Marker m;
    m.header.frame_id=map_frame_;m.header.stamp=ros::Time::now();
    m.type=visualization_msgs::Marker::TEXT_VIEW_FACING;
    m.ns="avoidance";m.pose.orientation.w=1.;
    m.pose.position.x=robot_state_.x();
    m.pose.position.y=robot_state_.y()-.5*planner_->config().width-.35;
    m.pose.position.z=.6;m.scale.z=.135;
    m.color.r=warn ? 1.f : .58f;m.color.g=warn ? .64f : 1.f;
    m.color.b=warn ? .25f : .95f;m.color.a=1.f;
    m.lifetime=ros::Duration(.45);
    m.text=state+(reason.empty() ? "" : " / "+reason);
    m.text+=last_emergency_ ? " / emergency" : "";
    status_pub_.publish(m);
  }

  void publishRobotMarker() {
    const auto& cfg = planner_->config();
    visualization_msgs::Marker m;
    m.header.frame_id = map_frame_;
    m.header.stamp = ros::Time::now();
    m.id = 0;
    m.type = visualization_msgs::Marker::CUBE;
    m.lifetime = ros::Duration(0.5);
    m.color.a = 1.0;
    m.color.g = 1.0;
    m.scale.x = cfg.length;
    m.scale.y = cfg.width;
    m.scale.z = marker_z_;
    m.pose.position.x = robot_state_(0);
    m.pose.position.y = robot_state_(1);
    m.pose.orientation = yawToQuat(robot_state_(2));
    robot_marker_pub_.publish(m);
    geometry_msgs::PolygonStamped body;
    body.header=m.header;
    const double c=std::cos(robot_state_.z()),s=std::sin(robot_state_.z());
    for (int k=0;k<4;++k) {
      const double x=(k==0 || k==3 ? .5 : -.5)*cfg.length;
      const double y=(k<2 ? .5 : -.5)*cfg.width;
      geometry_msgs::Point32 p;
      p.x=robot_state_.x()+c*x-s*y;p.y=robot_state_.y()+s*x+c*y;p.z=.12;
      body.polygon.points.push_back(p);
    }
    footprint_pub_.publish(body);
  }

  neupan::Vec2 last_output_ = neupan::Vec2::Zero();
  double last_plan_ms_ = 0.;
  ros::WallTime last_output_time_;
  ros::WallTime last_control_tick_;
  double last_command_interval_=0.,last_feedback_interval_=0.;
  double feedback_linear_tolerance_=0.,feedback_angular_tolerance_=0.;
  neupan::ExecutionFeedback feedback_policy_;
  size_t feedback_fault_samples_=0;
  ros::Subscriber motion_enabled_sub_;
  bool motion_enable_configured_=false,motion_enable_seen_=false,motion_enabled_=false;
  ros::WallTime last_motion_enable_time_;
  ros::Publisher emergency_pub_;
  ros::Subscriber applied_sub_;
  bool applied_feedback_configured_=false;
  ros::Time last_applied_feedback_stamp_;
  ros::Time last_applied_used_stamp_;
  neupan::Vec2 latest_applied_command_=neupan::Vec2::Zero();
  ros::Subscriber coverage_sub_;
  bool rotation_clearance_known_=false;
  ros::WallTime last_coverage_time_;
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::unique_ptr<neupan::NeuPANPlanner> planner_;
  std::unique_ptr<neupan::DynamicPrediction> motion_observer_;
  fw_mini::ApproachSpeed approach_;
  bool adapt_speed_=false;

  std::string map_frame_, base_frame_, lidar_frame_;
  double marker_size_, marker_z_;
  double scan_angle_min_, scan_angle_max_, scan_range_min_, scan_range_max_;
  int scan_downsample_;
  bool flip_angle_, include_initial_path_direction_;
  double scan_timeout_, pose_timeout_, stall_speed_, stall_timeout_;
  double external_path_timeout_;
  ros::Time last_external_path_;
  std::vector<neupan::InitialPath::PathPoint> external_path_;
  int solver_fail_grace_ = 5;

  int consecutive_unsolved_ = 0;
  bool scan_seen_ = false, stalled_ = false;
  ros::Time last_scan_time_;
  std::deque<sensor_msgs::LaserScan> pending_scans_;
  ros::Time last_progress_time_;

  neupan::Vec3 robot_state_ = neupan::Vec3::Zero();
  bool have_state_ = false;
  neupan::Mat2X obstacle_points_ = neupan::Mat2X(2, 0);
  neupan::Mat2X pending_points_=neupan::Mat2X(2,0);
  ros::Publisher pending_points_pub_;
  bool confirm_obstacles_=false;
  neupan::ObstacleEvidence obstacle_evidence_;
  neupan::ProximityStop proximity_stop_;
  bool proximity_configured_=false,proximity_bridge_ready_=false,last_emergency_=true;
  ros::WallTime proximity_cap_time_;
  ros::Publisher proximity_pub_;
  ros::Subscriber proximity_cap_sub_;
  std::deque<sensor_msgs::PointCloud2::ConstPtr> support_clouds_;

  ros::Publisher vel_pub_, plan_pub_, ref_state_pub_, ref_path_pub_, local_route_pub_,confirmed_points_pub_;
  ros::Publisher dune_markers_pub_, nrmp_markers_pub_, robot_marker_pub_, forecast_pub_;
  ros::Publisher footprint_pub_,status_pub_;
  ros::Publisher arrive_pub_, diag_pub_;
  ros::Subscriber scan_sub_, path_sub_, waypoints_sub_, goal_sub_,support_cloud_sub_;
  ros::Timer timer_;
};

int main(int argc, char** argv) {
#ifdef NEUPAN_CONFIRMATION_ONLY
  ros::init(argc, argv, "neupan_confirmation");
#else
  ros::init(argc, argv, "neupan_node");
#endif
  try {
    NeuPANNode node;
    ros::spin();
  } catch (const std::exception& ex) {
    ROS_FATAL("NeuPAN startup failed: %s", ex.what());
    return 1;
  }
  return 0;
}
