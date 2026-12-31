// Preserve close valid returns before separating localization and obstacle input.
#include <ros/ros.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <geometry_msgs/PolygonStamped.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
#include "near_ground_filter.hpp"
#include "near_obstacle_filter.hpp"
#include "spatial_support.hpp"
#include "livox_noise_quality.hpp"

class LivoxLocalFilter {
 public:
  LivoxLocalFilter() : pnh_("~"), listener_(buffer_) {
    pnh_.param<std::string>("target_frame", target_, "base_link");
    pnh_.param<std::string>("body_frame", body_, "body");
    pnh_.param("sensor_min_range", min_, 0.05);
    pnh_.param("max_range", max_, 10.0);
    pnh_.param("obstacle_min_clearance", obstacle_min_clearance_, 0.0);
    pnh_.param("self_filter", self_, true);
    pnh_.param("ground_filter", ground_, true);
    pnh_.param("ground_fit_radius", ground_config_.radius, 3.0);
    pnh_.param("ground_search_z_min", ground_config_.z_min, -.12);
    pnh_.param("ground_search_z_max", ground_config_.z_max, .12);
    pnh_.param("ground_tolerance", ground_config_.tolerance, .018);
    pnh_.param("ground_min_span_x", ground_config_.min_span_x, 1.0);
    pnh_.param("ground_min_span_y", ground_config_.min_span_y, .6);
    double slope_degrees; int ground_min_inliers;
    pnh_.param("ground_max_slope_degrees", slope_degrees, 10.);
    pnh_.param("ground_min_inliers", ground_min_inliers, 120);
    for (double value:{ground_config_.radius,ground_config_.tolerance,ground_config_.min_span_x,
                       ground_config_.min_span_y,slope_degrees})
      if (!std::isfinite(value) || value<=0.) throw std::runtime_error("invalid ground fit parameter");
    if (!std::isfinite(ground_config_.z_min) || !std::isfinite(ground_config_.z_max) ||
        ground_config_.z_min>=ground_config_.z_max || slope_degrees>20. || ground_min_inliers<3)
      throw std::runtime_error("invalid ground search/inliers/slope");
    ground_config_.max_slope=std::tan(slope_degrees*3.141592653589793/180.);
    ground_config_.min_inliers=ground_min_inliers;
    readVector("self_min", self_min_, 3);
    readVector("self_max", self_max_, 3);
    readVector("lidar_to_body_translation", trans_, 3);
    readVector("lidar_to_body_rotation", rot_, 9);
    for (const auto& item : std::vector<std::pair<std::string,std::vector<double>>>{
             {"mapping/extrinsic_T",trans_}, {"mapping/extrinsic_R",rot_}}) {
      std::vector<double> actual;
      if (pnh_.getParam(item.first,actual)) {
        if (actual.size()!=item.second.size()) throw std::runtime_error("sensor config extrinsic shape mismatch");
        for (size_t i=0;i<actual.size();++i)
          if (!std::isfinite(actual[i]) || std::abs(actual[i]-item.second[i])>1e-6)
            throw std::runtime_error("sensor config internal extrinsic differs from local filter");
      }
    }
    if (!pnh_.getParam("accept_tag_groups", groups_) || groups_.empty())
      throw std::runtime_error("accept_tag_groups required");
    if (!std::isfinite(min_) || !std::isfinite(max_) || min_ <= 0 || max_ <= min_)
      throw std::runtime_error("invalid sensor_min_range/max_range");
    if (!std::isfinite(obstacle_min_clearance_) || obstacle_min_clearance_ < 0.)
      throw std::runtime_error("obstacle_min_clearance must be finite and nonnegative");
    for (int i = 0; i < 3; ++i)
      if (self_min_[i] >= self_max_[i]) throw std::runtime_error("invalid self box");
    for (int group : groups_)
      if (group < 0 || group > 3) throw std::runtime_error("invalid Livox tag group");
    // A remounted sensor changes body->base TF, not this internal calibration.
    for (const auto& item : std::vector<std::pair<std::string,std::vector<double>>>{
             {"/mapping/extrinsic_T",trans_}, {"/mapping/extrinsic_R",rot_}}) {
      std::vector<double> actual;
      if (nh_.getParam(item.first, actual)) {
        if (actual.size() != item.second.size()) throw std::runtime_error("FAST-LIO extrinsic shape mismatch");
        for (size_t i=0; i<actual.size(); ++i)
          if (!std::isfinite(actual[i]) || std::abs(actual[i]-item.second[i])>1e-6)
            throw std::runtime_error("FAST-LIO internal extrinsic differs from local filter: "+item.first);
      }
    }
    raw_pub_ = nh_.advertise<livox_ros_driver2::CustomMsg>("filtered", 1);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1);
    diag_pub_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("diagnostics", 1);
    footprint_pub_=nh_.advertise<geometry_msgs::PolygonStamped>("/neupan/footprint",1,true);
    sub_ = nh_.subscribe("raw", 1, &LivoxLocalFilter::callback, this,
                          ros::TransportHints().tcpNoDelay());
    ROS_INFO("Livox local filter: %.2f m sensor minimum, %.2f m vehicle range, %.2f m obstacle exclusion from footprint; TF unchanged",
             min_, max_, obstacle_min_clearance_);
  }

 private:
  void readVector(const std::string& key, std::vector<double>& value, size_t n) {
    if (!pnh_.getParam(key,value) || value.size()!=n ||
        !std::all_of(value.begin(),value.end(),[](double v){return std::isfinite(v);}))
      throw std::runtime_error("invalid/missing vector: "+key);
  }

  void callback(const livox_ros_driver2::CustomMsg::ConstPtr& msg) {
    if (msg->point_num != msg->points.size()) {
      ROS_ERROR_THROTTLE(1., "Livox point_num/points mismatch; rejecting frame");
      return;
    }
    tf2::Transform to_base;
    try {
      const auto t = buffer_.lookupTransform(target_,body_,msg->header.stamp,ros::Duration(.02));
      const auto& q=t.transform.rotation; const auto& p=t.transform.translation;
      tf2::Quaternion quat(q.x,q.y,q.z,q.w);
      if (!std::isfinite(quat.length2()) || quat.length2()<1e-12)
        throw std::runtime_error("invalid body->base quaternion");
      quat.normalize();
      to_base=tf2::Transform(quat,tf2::Vector3(p.x,p.y,p.z));
    } catch (const std::exception& ex) {
      ROS_WARN_THROTTLE(1., "Local cloud waiting for existing %s -> %s TF: %s", body_.c_str(),target_.c_str(),ex.what());
      return; // Never emit a falsely clear scan when the transform is missing.
    }
    livox_ros_driver2::CustomMsg kept;
    kept.header=msg->header; kept.timebase=msg->timebase; kept.lidar_id=msg->lidar_id; kept.rsvd=msg->rsvd;
    kept.points.reserve(msg->points.size());
    std::vector<std::array<float,4>> points; points.reserve(msg->points.size());
    size_t invalid=0, tags=0, near=0, far=0, self=0,quality_rejected=0;
    size_t input_near=0, accepted_near=0;
    for (const auto& p : msg->points) {
      const double x=p.x,y=p.y,z=p.z;
      const double sensor_r2=x*x+y*y+z*z;
      if (!std::isfinite(sensor_r2)) {++invalid; continue;}
      if (sensor_r2<.25) ++input_near;
      const int group=(p.tag&0x30)>>4;
      if (std::find(groups_.begin(),groups_.end(),group)==groups_.end()) {++tags; continue;}
      if (sensor_r2<min_*min_) {++near; continue;}
      const tf2::Vector3 in_body(rot_[0]*x+rot_[1]*y+rot_[2]*z+trans_[0],
                                rot_[3]*x+rot_[4]*y+rot_[5]*z+trans_[1],
                                rot_[6]*x+rot_[7]*y+rot_[8]*z+trans_[2]);
      const auto base=to_base*in_body;
      if (!std::isfinite(base.length2())) {++invalid; continue;}
      if (base.length2()>max_*max_) {++far; continue;}
      if (self_ && base.x()>=self_min_[0] && base.x()<=self_max_[0] &&
          base.y()>=self_min_[1] && base.y()<=self_max_[1] &&
          base.z()>=self_min_[2] && base.z()<=self_max_[2]) {++self; continue;}
      kept.points.push_back(p); // Preserve original per-point time/tag/line/reflectivity.
      if (sensor_r2<.25) ++accepted_near;
      // Only the obstacle branch changes; FAST-LIO receives exactly the same
      // kept CustomMsg as before. Inspect ALL THREE confidence fields.
      if (neupan_perception::unreliableLivoxReturn(p.tag)) {++quality_rejected;continue;}
      points.push_back({float(base.x()),float(base.y()),float(base.z()),float(p.reflectivity)});
    }
    kept.point_num=kept.points.size();
    raw_pub_.publish(kept);
    const auto plane=ground_ ? neupan_perception::fitGround(points,ground_config_) : neupan_perception::GroundPlane{};
    const size_t ground_rejected=ground_ ? neupan_perception::removeGround(points,plane,ground_config_) : 0;
    const size_t obstacle_near_rejected=neupan_perception::removeNearFootprint(
        points, {self_min_[0],self_min_[1]}, {self_max_[0],self_max_[1]}, obstacle_min_clearance_);
    const auto support=neupan_perception::spatialSupport(points);
    sensor_msgs::PointCloud2 cloud;
    cloud.header=msg->header; cloud.header.frame_id=target_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(5,"x",1,sensor_msgs::PointField::FLOAT32,
        "y",1,sensor_msgs::PointField::FLOAT32,"z",1,sensor_msgs::PointField::FLOAT32,
        "intensity",1,sensor_msgs::PointField::FLOAT32,"support",1,sensor_msgs::PointField::FLOAT32);
    modifier.resize(points.size()); cloud.is_dense=true;
    sensor_msgs::PointCloud2Iterator<float> ix(cloud,"x"), iy(cloud,"y"), iz(cloud,"z"), it(cloud,"intensity");
    sensor_msgs::PointCloud2Iterator<float> is(cloud,"support");
    for (size_t i=0;i<points.size();++i) {
      const auto& p=points[i];*ix=p[0];*iy=p[1];*iz=p[2];*it=p[3];*is=support[i] ? 1.f : 0.f;
      ++ix;++iy;++iz;++it;++is;
    }
    cloud_pub_.publish(cloud);
    if ((ros::WallTime::now()-last_diag_).toSec()<.2) return;
    last_diag_=ros::WallTime::now();
    diagnostic_msgs::DiagnosticArray diagnostics;diagnostics.header=cloud.header;
    diagnostic_msgs::DiagnosticStatus status;status.name="Livox near-obstacle input";status.hardware_id="MID360S";
    status.level=ground_ && !plane.valid ? diagnostic_msgs::DiagnosticStatus::WARN : diagnostic_msgs::DiagnosticStatus::OK;
    status.message=ground_ && !plane.valid ? "ground fit unavailable; retaining points" : "current frame; ground removed only from obstacle branch";
    const auto kv=[&](const std::string& key,size_t value){diagnostic_msgs::KeyValue v;v.key=key;v.value=std::to_string(value);status.values.push_back(v);};
    kv("raw_points",msg->points.size());kv("accepted_points",points.size());kv("invalid_rejected",invalid);
    kv("lio_points",kept.points.size());kv("ground_rejected",ground_rejected);kv("ground_fit_valid",plane.valid);
    kv("obstacle_near_rejected",obstacle_near_rejected);
    kv("spatially_supported_points",std::count(support.begin(),support.end(),true));
    kv("obstacle_quality_rejected",quality_rejected);
    for (const auto& item:std::vector<std::pair<std::string,double>>{{"ground_z0",plane.c},{"ground_slope_x",plane.a},{"ground_slope_y",plane.b},
                                                                  {"obstacle_min_clearance",obstacle_min_clearance_}}) {
      diagnostic_msgs::KeyValue v;v.key=item.first;v.value=std::to_string(item.second);status.values.push_back(v);
    }
    kv("tag_rejected",tags);kv("sensor_min_rejected",near);kv("far_rejected",far);kv("self_rejected",self);
    kv("raw_within_sensor_0.5m",input_near);kv("accepted_within_sensor_0.5m",accepted_near);
    diagnostics.status.push_back(status);diag_pub_.publish(diagnostics);
    geometry_msgs::PolygonStamped footprint;footprint.header=cloud.header;
    for (const auto& corner:std::vector<std::array<double,2>>{
           {self_min_[0],self_min_[1]},{self_max_[0],self_min_[1]},
           {self_max_[0],self_max_[1]},{self_min_[0],self_max_[1]}}) {
      geometry_msgs::Point32 p;p.x=corner[0];p.y=corner[1];p.z=.01;footprint.polygon.points.push_back(p);
    }
    footprint_pub_.publish(footprint);
  }
  ros::NodeHandle nh_,pnh_;
  tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  ros::Subscriber sub_;ros::Publisher raw_pub_,cloud_pub_,diag_pub_,footprint_pub_;
  std::string target_,body_;double min_,max_,obstacle_min_clearance_;bool self_;
  bool ground_;neupan_perception::GroundConfig ground_config_;
  std::vector<double> self_min_,self_max_,trans_,rot_;std::vector<int> groups_;
  ros::WallTime last_diag_;
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"neupan_livox_filter");
  try {LivoxLocalFilter node;ros::spin();}
  catch (const std::exception& ex) {ROS_FATAL("Livox local filter: %s",ex.what());return 1;}
  return 0;
}
