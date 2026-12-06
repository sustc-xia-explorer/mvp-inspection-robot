// SPDX-License-Identifier: GPL-3.0-or-later
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

namespace {

using SportClient = unitree::robot::go2::SportClient;
using SportStateSubscriber =
    unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>;

class Go2SdkBridge {
 public:
  Go2SdkBridge() : private_nh_("~") {
    std::string network_interface;
    std::string dds_address;
    std::string kinematics;
    std::vector<double> max_speed;
    private_nh_.param<std::string>("network_interface", network_interface, "");
    private_nh_.param<std::string>("dds_address", dds_address, "");
    private_nh_.param<std::string>("robot/kinematics", kinematics, "");
    private_nh_.param("dry_run", dry_run_, false);
    private_nh_.param("keyboard_control", keyboard_control_, false);
    if (kinematics != "diff" || !private_nh_.getParam("robot/max_speed", max_speed) ||
        max_speed.size() != 2 || !std::isfinite(max_speed[0]) ||
        !std::isfinite(max_speed[1]) || max_speed[0] <= 0.0 || max_speed[1] <= 0.0) {
      throw std::runtime_error("Go2 requires a diff profile with positive vx and wz limits");
    }
    max_vx_ = max_speed[0];
    max_wz_ = max_speed[1];

    if (!dry_run_) {
      initDds(network_interface, dds_address);
      sport_ = std::make_unique<SportClient>();
      sport_->SetTimeout(0.2f);
      sport_->Init();
      sport_state_ = std::make_unique<SportStateSubscriber>("rt/sportmodestate");
      sport_state_->InitChannel([this](const void*) {
        last_state_ns_.store(ros::SteadyTime::now().toNSec());
      }, 1);
    }

    enabled_pub_ = private_nh_.advertise<std_msgs::Bool>("enabled", 1, true);
    state_pub_ = private_nh_.advertise<std_msgs::Bool>("state_ready", 1, true);
    sent_pub_ = private_nh_.advertise<geometry_msgs::Twist>("sent_cmd_vel", 1);
    command_sub_ = private_nh_.subscribe("cmd_vel", 1, &Go2SdkBridge::onCommand, this);
    emergency_stop_ = !keyboard_control_;
    if (!keyboard_control_) {
      stop_sub_ = nh_.subscribe("/neupan_emergency_stop", 1, &Go2SdkBridge::onEmergencyStop, this);
    }
    enable_srv_ = private_nh_.advertiseService("enable", &Go2SdkBridge::setEnabled, this);
    publishState(enabled_pub_, false);
    state_ready_ = stateReady();
    publishState(state_pub_, state_ready_);
    timer_ = private_nh_.createWallTimer(ros::WallDuration(0.05), &Go2SdkBridge::tick, this);
    ROS_INFO("Go2 SDK bridge ready (%s). Motion disabled%s.",
             keyboard_control_ ? "keyboard" : "NeuPAN", dry_run_ ? " (dry run)" : "");
  }

  ~Go2SdkBridge() {
    disable("bridge shutting down");
    if (sport_state_) {
      sport_state_->CloseChannel();
    }
  }

 private:
  static void initDds(const std::string& network_interface, const std::string& address) {
    auto* factory = unitree::robot::ChannelFactory::Instance();
    if (address.empty()) {
      if (network_interface.empty()) {
        throw std::runtime_error("set dds_address or network_interface for Go2 SDK2");
      }
      factory->Init(0, network_interface);
      return;
    }
    in_addr ipv4{};
    if (inet_pton(AF_INET, address.c_str(), &ipv4) != 1) {
      throw std::runtime_error("dds_address must be a local IPv4 address");
    }
    // Bind the robot subnet address explicitly when one NIC has several IPs.
    const std::string xml =
        "<CycloneDDS><Domain><General><Interfaces><NetworkInterface address=\"" +
        address + "\"/></Interfaces></General></Domain></CycloneDDS>";
    factory->Init(unitree::common::JsonMap{{"DomainId", 0u}, {"Config", xml}});
  }

  static void publishState(const ros::Publisher& pub, bool value) {
    std_msgs::Bool msg;
    msg.data = value;
    pub.publish(msg);
  }

  bool stateReady() const {
    const uint64_t received_ns = last_state_ns_.load();
    return dry_run_ ||
           (received_ns != 0 && ros::SteadyTime::now().toNSec() - received_ns < 750000000ULL);
  }

  bool stopRobot() {
    try {
      if (sport_) {
        const int status = sport_->StopMove();
        if (status != 0) {
          ROS_ERROR("Go2 StopMove returned %d", status);
          return false;
        }
      }
    } catch (const std::exception& ex) {
      ROS_ERROR("Go2 StopMove failed: %s", ex.what());
      return false;
    }
    sent_pub_.publish(geometry_msgs::Twist());
    moving_ = false;
    return true;
  }

  bool disable(const char* reason) {
    if (!enabled_) return true;
    enabled_ = false;
    have_command_ = false;
    const bool stopped = stopRobot();
    publishState(enabled_pub_, false);
    ROS_WARN("Go2 motion disabled: %s", reason);
    return stopped;
  }

  bool setEnabled(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    if (!request.data) {
      response.success = disable("operator request");
      response.message = response.success ? "disabled" : "disabled; SDK stop failed";
    } else if (emergency_stop_ || !stateReady() || command_sub_.getNumPublishers() != 1) {
      response.success = false;
      response.message = "need fresh Go2 state, one velocity publisher, and clearance to move";
    } else {
      if (!enabled_) {
        enabled_ = true;
        have_command_ = false;
        last_command_time_ = ros::SteadyTime::now();
        publishState(enabled_pub_, true);
      }
      response.success = true;
      response.message = "enabled";
    }
    return true;
  }

  void onCommand(const geometry_msgs::Twist::ConstPtr& msg) {
    if (!enabled_) return;
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
        !std::isfinite(msg->angular.z) || (!keyboard_control_ && std::abs(msg->linear.y) > 1e-6)) {
      disable("invalid Go2 velocity command");
      return;
    }
    command_.linear.x = std::clamp(msg->linear.x, -max_vx_, max_vx_);
    if (keyboard_control_) {
      command_.linear.y = std::clamp(msg->linear.y, -max_vx_, max_vx_);
      const double speed = std::hypot(command_.linear.x, command_.linear.y);
      if (speed > max_vx_) {
        command_.linear.x *= max_vx_ / speed;
        command_.linear.y *= max_vx_ / speed;
      }
    }
    command_.angular.z = std::clamp(msg->angular.z, -max_wz_, max_wz_);
    last_command_time_ = ros::SteadyTime::now();
    have_command_ = true;
  }

  void onEmergencyStop(const std_msgs::Bool::ConstPtr& msg) {
    emergency_stop_ = msg->data;
    if (emergency_stop_) disable("NeuPAN emergency stop");
  }

  void tick(const ros::WallTimerEvent&) {
    const bool ready = stateReady();
    if (ready != state_ready_) {
      state_ready_ = ready;
      publishState(state_pub_, ready);
    }
    if (!enabled_) return;
    if (!ready || command_sub_.getNumPublishers() != 1 ||
        (ros::SteadyTime::now() - last_command_time_).toSec() > 0.35) {
      disable("stale Go2 state or velocity command");
      return;
    }
    if (!have_command_) return;
    if (command_.linear.x == 0.0 && command_.linear.y == 0.0 && command_.angular.z == 0.0) {
      if (moving_ && !stopRobot()) disable("SDK stop failed");
      return;
    }

    const int status = sport_
        ? sport_->Move(command_.linear.x, command_.linear.y, command_.angular.z)
        : 0;
    if (status != 0) {
      ROS_ERROR("Go2 Move returned %d", status);
      disable("SDK move failed");
      return;
    }
    moving_ = true;
    sent_pub_.publish(command_);
  }

  ros::NodeHandle nh_, private_nh_;
  ros::Publisher enabled_pub_, state_pub_, sent_pub_;
  ros::Subscriber command_sub_, stop_sub_;
  ros::ServiceServer enable_srv_;
  ros::WallTimer timer_;
  double max_vx_, max_wz_;
  bool dry_run_ = false, enabled_ = false, emergency_stop_ = true;
  bool keyboard_control_ = false;
  bool state_ready_ = false, have_command_ = false, moving_ = false;
  ros::SteadyTime last_command_time_;
  geometry_msgs::Twist command_;
  std::atomic<uint64_t> last_state_ns_{0};
  std::unique_ptr<SportClient> sport_;
  std::unique_ptr<SportStateSubscriber> sport_state_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "go2_bridge");
  try {
    Go2SdkBridge bridge;
    ros::spin();
  } catch (const std::exception& ex) {
    ROS_FATAL("Go2 bridge: %s", ex.what());
    return 1;
  }
  return 0;
}
