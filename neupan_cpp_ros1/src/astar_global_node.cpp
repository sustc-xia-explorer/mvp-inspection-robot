/*
 * Global grid planner for NeuPAN. The eight-connected A* search is ported
 * from the original ROS2 astar_global_node.
 *
 * This program is free software under the GNU General Public License v3+.
 */

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kSqrt2 = 1.4142135623730951;

struct Point {
  double x;
  double y;
};

struct Goal {
  Point position;
  double yaw;
};

double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

class PlanningGrid {
 public:
  PlanningGrid(const nav_msgs::OccupancyGrid& map, double radius)
      : resolution_(map.info.resolution),
        origin_{map.info.origin.position.x, map.info.origin.position.y} {
    const size_t count = static_cast<size_t>(map.info.width) * map.info.height;
    if (count == 0 || count > static_cast<size_t>(std::numeric_limits<int>::max()) ||
        count != map.data.size() || !std::isfinite(resolution_) || resolution_ <= 0.0 ||
        !std::isfinite(origin_.x) || !std::isfinite(origin_.y))
      throw std::invalid_argument("invalid occupancy grid dimensions or origin");
    width_ = static_cast<int>(map.info.width);
    height_ = static_cast<int>(map.info.height);
    const auto& q = map.info.origin.orientation;
    tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
    if (!std::isfinite(orientation.length2()) || orientation.length2() < 1e-12)
      throw std::invalid_argument("invalid occupancy grid orientation");
    orientation.normalize();
    double roll, pitch, yaw;
    tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
    if (std::abs(roll) > 1e-3 || std::abs(pitch) > 1e-3)
      throw std::invalid_argument("occupancy grid must lie in the map XY plane");
    cosine_ = std::cos(yaw);
    sine_ = std::sin(yaw);
    blocked_.resize(count);

    // Include the extent of both cells when bounding point-to-obstacle distance.
    const double margin = radius / resolution_ + kSqrt2;
    if (2.0 * margin >= std::min(width_, height_)) {
      std::fill(blocked_.begin(), blocked_.end(), true);
      return;
    }

    std::vector<std::pair<int, int>> offsets;
    const int cells = static_cast<int>(std::ceil(margin));
    for (int dy = -cells; dy <= cells; ++dy) {
      const int lim = static_cast<int>(std::floor(
          std::sqrt(std::max(0.0, margin * margin - static_cast<double>(dy) * dy))));
      for (int dx = -lim; dx <= lim; ++dx)
        if (std::hypot(dx, dy) <= margin) offsets.emplace_back(dx, dy);
    }
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const int id = y * width_ + x;
        const bool at_edge = std::min({x + 0.5, y + 0.5,
                                       width_ - x - 0.5, height_ - y - 0.5}) < margin;
        if (map.data[id] < 0 || at_edge) blocked_[id] = true;
        if (map.data[id] < 50) continue;
        for (const auto& [dx, dy] : offsets) {
          const int nx = x + dx, ny = y + dy;
          if (nx >= 0 && nx < width_ && ny >= 0 && ny < height_)
            blocked_[ny * width_ + nx] = true;
        }
      }
    }
  }

  bool segmentClear(Point from, Point to) const {
    const Point a = gridPoint(from), b = gridPoint(to);
    const int start = cell(a), goal = cell(b);
    if (!free(start) || !free(goal)) return false;
    int x = start % width_, y = start / width_;
    const int gx = goal % width_, gy = goal / width_;
    const int sx = b.x > a.x ? 1 : -1, sy = b.y > a.y ? 1 : -1;
    const double infinity = std::numeric_limits<double>::infinity();

    while (x != gx || y != gy) {
      const double tx = x == gx ? infinity : (x + (sx > 0) - a.x) / (b.x - a.x);
      const double ty = y == gy ? infinity : (y + (sy > 0) - a.y) / (b.y - a.y);
      if (std::abs(tx - ty) < 1e-10) {
        if (!free(y * width_ + x + sx) || !free((y + sy) * width_ + x))
          return false;
        x += sx;
        y += sy;
      } else if (tx < ty) {
        x += sx;
      } else {
        y += sy;
      }
      if (!free(y * width_ + x)) return false;
    }
    return true;
  }

  std::vector<Point> plan(Point start, Point goal) const {
    if (segmentClear(start, goal)) return {start, goal};
    const int source = cell(gridPoint(start)), target = cell(gridPoint(goal));
    if (!free(source) || !free(target)) return {};
    const auto cells = astar(source, target);
    if (cells.empty()) return {};

    std::vector<Point> bends{start};
    for (size_t i = 0; i < cells.size(); ++i) {
      const int id = cells[i];
      if (i > 0 && i + 1 < cells.size() && id - cells[i - 1] == cells[i + 1] - id)
        continue;
      const double x = (id % width_ + 0.5) * resolution_;
      const double y = (id / width_ + 0.5) * resolution_;
      bends.push_back({origin_.x + cosine_ * x - sine_ * y,
                       origin_.y + sine_ * x + cosine_ * y});
    }
    bends.push_back(goal);

    std::vector<Point> path{start};
    for (size_t i = 1; i + 1 < bends.size(); ++i) {
      if (!segmentClear(path.back(), bends[i + 1]))
        path.push_back(bends[i]);
    }
    path.push_back(goal);
    return path;
  }

 private:
  Point gridPoint(Point world) const {
    const double x = world.x - origin_.x, y = world.y - origin_.y;
    return {(cosine_ * x + sine_ * y) / resolution_,
            (-sine_ * x + cosine_ * y) / resolution_};
  }

  int cell(Point p) const {
    if (!(p.x >= 0.0 && p.x < width_ && p.y >= 0.0 && p.y < height_)) return -1;
    return static_cast<int>(p.y) * width_ + static_cast<int>(p.x);
  }

  bool free(int id) const {
    return id >= 0 && static_cast<size_t>(id) < blocked_.size() && !blocked_[id];
  }

  std::vector<int> astar(int start, int goal) const {
    std::vector<float> g(blocked_.size(), std::numeric_limits<float>::infinity());
    std::vector<int> came(blocked_.size(), -1);
    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

    const int gx = goal % width_, gy = goal / width_;
    const auto heuristic = [&](int i) {
      const int dx = std::abs(i % width_ - gx), dy = std::abs(i / width_ - gy);
      return static_cast<float>(dx + dy + (kSqrt2 - 2.0) * std::min(dx, dy));
    };
    g[start] = 0.0f;
    open.emplace(heuristic(start), start);

    while (!open.empty()) {
      const auto [score, current] = open.top();
      open.pop();
      if (score > g[current] + heuristic(current) + 1e-3f) continue;
      if (current == goal) break;
      const int x = current % width_, y = current / width_;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) continue;
          const int nx = x + dx, ny = y + dy;
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) continue;
          const int next = ny * width_ + nx;
          if (!free(next)) continue;
          const bool diagonal = dx != 0 && dy != 0;
          if (diagonal && (!free(y * width_ + nx) || !free(ny * width_ + x))) continue;
          const float cost = g[current] + (diagonal ? kSqrt2 : 1.0);
          if (cost >= g[next]) continue;
          g[next] = cost;
          came[next] = current;
          open.emplace(cost + heuristic(next), next);
        }
      }
    }
    if (came[goal] == -1 && start != goal) return {};
    std::vector<int> path;
    for (int i = goal; i != -1; i = came[i]) path.push_back(i);
    std::reverse(path.begin(), path.end());
    return path;
  }

  double resolution_;
  Point origin_;
  double cosine_, sine_;
  int width_, height_;
  std::vector<uint8_t> blocked_;
};

Point closestOnSegment(Point p, Point a, Point b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double length_squared = dx * dx + dy * dy;
  if (length_squared == 0.0) return a;
  const double t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) /
                                  length_squared, 0.0, 1.0);
  return {a.x + t * dx, a.y + t * dy};
}

class AStarGlobalNode {
 public:
  AStarGlobalNode() : pnh_("~"), listener_(buffer_) {
    std::string map_topic, goal_topic, robot_config;
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("map_topic", map_topic, "/map");
    pnh_.param<std::string>("goal_topic", goal_topic, "/goal_pose");
    pnh_.param<std::string>("robot_config", robot_config, "");
    pnh_.param("robot_radius", radius_, 0.45);
    pnh_.param("map_timeout", map_timeout_, 0.0);
    if (!robot_config.empty()) {
      const auto config = YAML::LoadFile(robot_config);
      const double length = config["robot"]["length"].as<double>();
      const double width = config["robot"]["width"].as<double>();
      const double clearance = config["collision_threshold"].as<double>(0.05);
      if (!std::isfinite(length) || !std::isfinite(width) || !std::isfinite(clearance) ||
          length <= 0.0 || width <= 0.0 || clearance < 0.0)
        throw std::invalid_argument("invalid robot footprint or clearance");
      radius_ = std::hypot(length, width) / 2.0 + clearance;
    }
    if (!std::isfinite(radius_) || radius_ <= 0.0 ||
        !std::isfinite(map_timeout_) || map_timeout_ < 0.0)
      throw std::invalid_argument("invalid A* radius or map timeout");

    path_pub_ = nh_.advertise<nav_msgs::Path>("/initial_path", 1, true);
    map_sub_ = nh_.subscribe(map_topic, 1, &AStarGlobalNode::onMap, this);
    goal_sub_ = nh_.subscribe(goal_topic, 1, &AStarGlobalNode::onGoal, this);
    timer_ = nh_.createTimer(ros::Duration(0.2), [this](const ros::TimerEvent&) { update(); });
    ROS_INFO("A* ready on %s, robot radius and clearance %.3f m", map_topic.c_str(), radius_);
  }

 private:
  void onMap(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    map_ = msg;
    map_time_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
  }

  void onGoal(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    route_.clear();
    const Point target{msg->pose.position.x, msg->pose.position.y};
    const auto& q = msg->pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (msg->header.frame_id != map_frame_ || !std::isfinite(target.x) ||
        !std::isfinite(target.y) || !std::isfinite(yaw)) {
      goal_.reset();
      stop("A* goal must be a finite point in the map frame");
      return;
    }
    goal_ = Goal{target, yaw};
    update();
  }

  void update() {
    if (!goal_) return;
    const double age = (ros::Time::now() - map_time_).toSec();
    if (!map_ || map_->header.frame_id != map_frame_ ||
        (map_timeout_ > 0.0 && (age > map_timeout_ || age < -0.1))) {
      stop("A* waiting for a current occupancy grid");
      return;
    }
    if (map_ != planned_map_) {
      planned_map_ = map_;
      grid_.reset();
      try {
        grid_.emplace(*map_, radius_);
      } catch (const std::invalid_argument& ex) {
        ROS_WARN_THROTTLE(2.0, "A* map rejected: %s", ex.what());
      }
    }
    if (!grid_) {
      stop("A* occupancy grid is invalid");
      return;
    }

    Point start;
    try {
      const auto tf = buffer_.lookupTransform(map_frame_, base_frame_, ros::Time(0));
      const double pose_age = (ros::Time::now() - tf.header.stamp).toSec();
      if (!tf.header.stamp.isZero() && (pose_age > 0.5 || pose_age < -0.1)) {
        stop("A* waiting for a current robot pose");
        return;
      }
      start = {tf.transform.translation.x, tf.transform.translation.y};
    } catch (const tf2::TransformException&) {
      stop("A* waiting for map to base transform");
      return;
    }

    if (!remainingRouteIsClear(start)) {
      route_ = grid_->plan(start, goal_->position);
      if (route_.empty()) {
        stop("A* found no route through observed free space");
        return;
      }
      ROS_INFO("A* published %zu waypoints to (%.2f, %.2f)", route_.size(),
               goal_->position.x, goal_->position.y);
    }
    publishPath();
  }

  bool remainingRouteIsClear(Point start) const {
    if (route_.size() < 2) return false;
    double best = std::numeric_limits<double>::infinity();
    size_t next = 1;
    Point projection = route_.front();
    for (size_t i = 1; i < route_.size(); ++i) {
      const Point p = closestOnSegment(start, route_[i - 1], route_[i]);
      const double error = distance(start, p);
      if (error < best) {
        best = error;
        projection = p;
        next = i;
      }
    }
    if (best > radius_ || !grid_->segmentClear(start, projection) ||
        !grid_->segmentClear(projection, route_[next]))
      return false;
    for (size_t i = next + 1; i < route_.size(); ++i)
      if (!grid_->segmentClear(route_[i - 1], route_[i])) return false;
    return true;
  }

  void stop(const char* reason) {
    ROS_WARN_THROTTLE(2.0, "%s", reason);
    route_.clear();
    publishPath();
  }

  void publishPath() {
    nav_msgs::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = ros::Time::now();
    for (size_t i = 0; i < route_.size(); ++i) {
      const Point p = route_[i];
      const Point next = i + 1 < route_.size() ? route_[i + 1] : p;
      const double yaw = i + 1 < route_.size() ? std::atan2(next.y - p.y, next.x - p.x)
                                                : goal_->yaw;
      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      pose.pose.orientation.z = std::sin(yaw / 2.0);
      pose.pose.orientation.w = std::cos(yaw / 2.0);
      path.poses.push_back(pose);
    }
    path_pub_.publish(path);
  }

  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  ros::Subscriber map_sub_, goal_sub_;
  ros::Publisher path_pub_;
  ros::Timer timer_;
  std::string map_frame_, base_frame_;
  double radius_, map_timeout_;
  nav_msgs::OccupancyGrid::ConstPtr map_, planned_map_;
  ros::Time map_time_;
  std::optional<PlanningGrid> grid_;
  std::optional<Goal> goal_;
  std::vector<Point> route_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "astar_global_node");
  try {
    AStarGlobalNode node;
    ros::spin();
  } catch (const std::exception& ex) {
    ROS_FATAL("A* startup failed: %s", ex.what());
    return 1;
  }
  return 0;
}
