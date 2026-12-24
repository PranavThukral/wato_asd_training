#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

#include "control_node.hpp"

using Pose2d = ControlNode::Pose2d;

namespace
{

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle)
{
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

double poseYaw(const geometry_msgs::msg::Pose& pose)
{
  const auto& q = pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// The robot turns about its wheel axle, which is lidar_offset behind the pose being predicted.
Pose2d integrate(const Pose2d& start, double linear, double angular, double duration,
  double lidar_offset)
{
  Pose2d result = start;
  result.x -= lidar_offset * std::cos(start.yaw);
  result.y -= lidar_offset * std::sin(start.yaw);
  if (std::abs(angular) < 1e-6) {
    result.x += linear * duration * std::cos(start.yaw);
    result.y += linear * duration * std::sin(start.yaw);
  } else {
    const double radius = linear / angular;
    result.x += radius * (std::sin(start.yaw + angular * duration) - std::sin(start.yaw));
    result.y -= radius * (std::cos(start.yaw + angular * duration) - std::cos(start.yaw));
  }
  result.yaw = normalizeAngle(start.yaw + angular * duration);
  result.x += lidar_offset * std::cos(result.yaw);
  result.y += lidar_offset * std::sin(result.yaw);
  return result;
}

// Recovery gives up after this many commands in a row (one second) and lets the robot think again.
constexpr int kRecoveryCycles = 20;

}  // namespace

ControlNode::ControlNode(): Node("control"), control_(robot::ControlCore(this->get_logger()))
{
  const auto lookahead = declare_parameter<double>("lookahead_distance", 0.50);
  const auto goal_tolerance = declare_parameter<double>("goal_tolerance", 0.20);
  const auto max_linear = declare_parameter<double>("max_linear_speed", 0.20);
  const auto max_angular = declare_parameter<double>("max_angular_speed", 0.60);
  const auto emergency_distance = declare_parameter<double>("emergency_distance", 0.35);
  input_timeout_ = declare_parameter<double>("input_timeout", 0.75);
  path_timeout_ = declare_parameter<double>("path_timeout", 1.00);
  map_timeout_ = declare_parameter<double>("map_timeout", 0.75);
  footprint_radius_ = declare_parameter<double>("footprint_radius", 1.90);
  collision_horizon_ = declare_parameter<double>("collision_horizon", 0.80);
  collision_margin_ = declare_parameter<double>("collision_margin", 0.10);
  control_delay_ = declare_parameter<double>("control_delay", 0.15);
  braking_deceleration_ = declare_parameter<double>("braking_deceleration", 0.50);
  collision_step_ = declare_parameter<double>("collision_step", 0.025);
  linear_acceleration_limit_ = declare_parameter<double>("linear_acceleration_limit", 0.40);
  angular_acceleration_limit_ = declare_parameter<double>("angular_acceleration_limit", 1.50);
  lidar_offset_ = declare_parameter<double>("lidar_offset", 1.30);
  body_front_ = declare_parameter<double>("body_front", 0.20);
  body_rear_ = declare_parameter<double>("body_rear", 1.80);
  body_half_width_ = declare_parameter<double>("body_half_width", 0.70);
  if (!(lookahead > 0.0) || !(goal_tolerance > 0.0) || !(max_linear > 0.0) ||
      !(max_angular > 0.0) || !(emergency_distance > 0.0) || !(input_timeout_ > 0.0) ||
      !(path_timeout_ > 0.0) || !(map_timeout_ > 0.0) || !(footprint_radius_ > 0.0) ||
      !(collision_horizon_ > 0.0) || !(collision_margin_ >= 0.0) || !(control_delay_ >= 0.0) ||
      !(braking_deceleration_ > 0.0) || !(collision_step_ > 0.0) ||
      !(linear_acceleration_limit_ > 0.0) || !(angular_acceleration_limit_ > 0.0) ||
      !(lidar_offset_ >= 0.0) || !(body_front_ >= 0.0) || !(body_rear_ > 0.0) ||
      !(body_half_width_ > 0.0)) {
    throw std::invalid_argument("Invalid controller parameters");
  }
  control_.configure(lookahead, goal_tolerance, max_linear, max_angular, lidar_offset_);
  emergency_distance_ = emergency_distance;
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    "/path", 10, std::bind(&ControlNode::pathCallback, this, std::placeholders::_1));
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&ControlNode::odomCallback, this, std::placeholders::_1));
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar", rclcpp::SensorDataQoS(), std::bind(&ControlNode::scanCallback, this, std::placeholders::_1));
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&ControlNode::mapCallback, this, std::placeholders::_1));
  timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&ControlNode::controlLoop, this));
  publishStop();
}

void ControlNode::pathCallback(nav_msgs::msg::Path::SharedPtr msg)
{
  if (msg) {
    // A path to somewhere else is a new task, so nothing learnt on the way to the last goal holds.
    if (!msg->poses.empty()) {
      const auto& end = msg->poses.back().pose.position;
      if (std::hypot(end.x - path_end_x_, end.y - path_end_y_) > 1e-3) resetProgress();
      path_end_x_ = end.x;
      path_end_y_ = end.y;
    }
    control_.setPath(*msg);
    path_frame_id_ = msg->header.frame_id;
    last_path_stamp_ = rclcpp::Time(msg->header.stamp);
    last_path_receive_ = std::chrono::steady_clock::now();
  }
}

void ControlNode::odomCallback(nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (msg && std::isfinite(msg->pose.pose.position.x) && std::isfinite(msg->pose.pose.position.y) &&
      std::isfinite(msg->pose.pose.orientation.x) && std::isfinite(msg->pose.pose.orientation.y) &&
      std::isfinite(msg->pose.pose.orientation.z) && std::isfinite(msg->pose.pose.orientation.w) &&
      msg->pose.pose.orientation.x * msg->pose.pose.orientation.x +
      msg->pose.pose.orientation.y * msg->pose.pose.orientation.y +
      msg->pose.pose.orientation.z * msg->pose.pose.orientation.z +
      msg->pose.pose.orientation.w * msg->pose.pose.orientation.w > 1e-8) {
    odom_ = std::move(msg);
    last_odom_stamp_ = rclcpp::Time(odom_->header.stamp);
    last_odom_receive_ = std::chrono::steady_clock::now();
  }
}

void ControlNode::scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!msg || msg->ranges.empty() || !std::isfinite(msg->angle_min) || !std::isfinite(msg->angle_max) ||
      !std::isfinite(msg->angle_increment) || !std::isfinite(msg->range_min) ||
      !std::isfinite(msg->range_max) || msg->angle_increment == 0.0 ||
      !(msg->range_max > msg->range_min)) return;
  bool usable = false;
  for (const double range : msg->ranges) {
    if ((std::isinf(range) && range > 0.0) ||
        (std::isfinite(range) && range >= msg->range_min && range <= msg->range_max)) {
      usable = true;
      break;
    }
  }
  // An all-NaN scan must not refresh the safety watchdog.
  if (!usable) return;
  scan_ = std::move(msg);
  last_scan_stamp_ = rclcpp::Time(scan_->header.stamp);
  last_scan_receive_ = std::chrono::steady_clock::now();
}

void ControlNode::mapCallback(nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg || msg->info.width == 0 || msg->info.height == 0 || msg->data.empty()) return;
  if (msg->data.size() != static_cast<std::size_t>(msg->info.width) * msg->info.height) return;
  map_ = std::move(msg);
  last_map_stamp_ = rclcpp::Time(map_->header.stamp);
  last_map_receive_ = std::chrono::steady_clock::now();
}

void ControlNode::publishStop()
{
  previous_command_ = geometry_msgs::msg::Twist();
  previous_command_time_ = std::chrono::steady_clock::now();
  cmd_pub_->publish(previous_command_);
}

void ControlNode::resetProgress()
{
  blocked_cycles_ = 0;
  recovery_cycles_ = 0;
  turn_direction_ = 0;
  turn_reversed_ = false;
}

bool ControlNode::inputsFresh(const rclcpp::Time& now) const
{
  const auto steady_now = std::chrono::steady_clock::now();
  const auto freshSteady = [steady_now](const std::chrono::steady_clock::time_point& received,
      double timeout) {
      if (received.time_since_epoch().count() == 0) return false;
      return std::chrono::duration<double>(steady_now - received).count() <= timeout;
    };
  if (!freshSteady(last_odom_receive_, input_timeout_) ||
      !freshSteady(last_scan_receive_, input_timeout_) ||
      !freshSteady(last_map_receive_, map_timeout_) ||
      !freshSteady(last_path_receive_, path_timeout_)) return false;

  // A map is only navigation-ready after a real scan has been fused. Its initial
  // diagnostic publication deliberately has a zero timestamp.
  if (last_map_stamp_.nanoseconds() == 0) return false;
  if (now.nanoseconds() <= 0) return true;
  const auto sourceAgeOkay = [&now](const rclcpp::Time& stamp, double timeout, bool required) {
      if (required && stamp.nanoseconds() == 0) return false;
      if (stamp.nanoseconds() == 0) return true;
      const double age = (now - stamp).seconds();
      return age >= -0.25 && age <= timeout;
    };
  return sourceAgeOkay(last_odom_stamp_, input_timeout_, false) &&
    sourceAgeOkay(last_scan_stamp_, input_timeout_, false) &&
    sourceAgeOkay(last_map_stamp_, map_timeout_, true) &&
    sourceAgeOkay(last_path_stamp_, path_timeout_, false);
}

bool ControlNode::scanCovers(double x, double y) const
{
  if (!scan_ || !odom_ || scan_->ranges.empty() || scan_->angle_increment == 0.0) return false;
  const double dx = x - odom_->pose.pose.position.x;
  const double dy = y - odom_->pose.pose.position.y;
  const double distance = std::hypot(dx, dy);
  const double angle = normalizeAngle(std::atan2(dy, dx) -
    std::atan2(2.0 * (odom_->pose.pose.orientation.w * odom_->pose.pose.orientation.z +
      odom_->pose.pose.orientation.x * odom_->pose.pose.orientation.y),
      1.0 - 2.0 * (odom_->pose.pose.orientation.y * odom_->pose.pose.orientation.y +
        odom_->pose.pose.orientation.z * odom_->pose.pose.orientation.z)));
  const double increment = scan_->angle_increment;
  const double raw_index = (angle - scan_->angle_min) / increment;
  const auto index = static_cast<long>(std::llround(raw_index));
  if (index < 0 || index >= static_cast<long>(scan_->ranges.size())) return false;
  const double beam_angle = scan_->angle_min + static_cast<double>(index) * increment;
  if (std::abs(normalizeAngle(angle - beam_angle)) > std::max(0.04, std::abs(increment) * 0.75)) return false;
  const double range = scan_->ranges[static_cast<std::size_t>(index)];
  if (std::isinf(range) && range > 0.0) return distance <= scan_->range_max;
  if (!std::isfinite(range) || range < scan_->range_min) return false;
  return distance <= range + collision_margin_;
}

bool ControlNode::footprintClear(double x, double y, bool allow_unknown) const
{
  if (!map_ || map_->info.resolution <= 0.0f || map_->data.empty()) return false;
  const auto& origin = map_->info.origin;
  const auto& q = origin.orientation;
  const double origin_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  if (std::abs(origin_yaw) > 1e-3) return false;
  const double radius = footprint_radius_ + collision_margin_;
  const double resolution = map_->info.resolution;
  const int min_x = static_cast<int>(std::floor((x - radius - origin.position.x) / resolution));
  const int max_x = static_cast<int>(std::floor((x + radius - origin.position.x) / resolution));
  const int min_y = static_cast<int>(std::floor((y - radius - origin.position.y) / resolution));
  const int max_y = static_cast<int>(std::floor((y + radius - origin.position.y) / resolution));
  for (int gy = min_y; gy <= max_y; ++gy) {
    for (int gx = min_x; gx <= max_x; ++gx) {
      if (gx < 0 || gy < 0 || gx >= static_cast<int>(map_->info.width) ||
          gy >= static_cast<int>(map_->info.height)) return false;
      const double cell_x = origin.position.x + (static_cast<double>(gx) + 0.5) * resolution;
      const double cell_y = origin.position.y + (static_cast<double>(gy) + 0.5) * resolution;
      if (std::hypot(cell_x - x, cell_y - y) > radius) continue;
      const auto value = map_->data[static_cast<std::size_t>(gy) * map_->info.width + gx];
      if (value >= 100) return false;
      if (value < 0 && !allow_unknown) {
        // The odometry pose is the lidar frame, so the chassis itself can
        // legitimately occupy cells that the lidar cannot observe behind it.
        const bool current_footprint = odom_ &&
          std::hypot(cell_x - odom_->pose.pose.position.x, cell_y - odom_->pose.pose.position.y) <=
          footprint_radius_ + resolution;
        if (!current_footprint && !scanCovers(cell_x, cell_y)) return false;
      }
    }
  }
  return true;
}

bool ControlNode::scanArcClear(const geometry_msgs::msg::Pose& pose,
  const geometry_msgs::msg::Twist& command) const
{
  if (!scan_) return false;
  if (command.linear.x > 1e-6) {
    double nearest_front = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
      const double angle = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
      const double range = scan_->ranges[i];
      if (std::abs(angle) <= 0.65 && std::isfinite(range) && range >= scan_->range_min && range < scan_->range_max) {
        nearest_front = std::min(nearest_front, range);
      }
    }
    const double stopping_distance = command.linear.x * control_delay_ +
      command.linear.x * command.linear.x / (2.0 * braking_deceleration_);
    if (nearest_front < footprint_radius_ + collision_margin_ + stopping_distance) return false;
  }

  const double start_yaw = std::atan2(2.0 * (pose.orientation.w * pose.orientation.z +
      pose.orientation.x * pose.orientation.y),
    1.0 - 2.0 * (pose.orientation.y * pose.orientation.y +
      pose.orientation.z * pose.orientation.z));
  const Pose2d start{pose.position.x, pose.position.y, start_yaw};
  const double horizon = std::max(collision_horizon_, control_delay_ + 0.1);
  const int samples = std::max(1, static_cast<int>(std::ceil(horizon / collision_step_)));
  for (int sample = 0; sample <= samples; ++sample) {
    const double t = horizon * static_cast<double>(sample) / samples;
    const auto predicted = integrate(start, command.linear.x, command.angular.z, t, lidar_offset_);
    if (obstacleDistance(predicted.x, predicted.y) <= footprint_radius_ + collision_margin_) return false;
    if (!bodyClear(start, predicted)) return false;
  }
  return true;
}

// From a point to the nearest thing the lidar can see right now.
double ControlNode::obstacleDistance(double x, double y) const
{
  const auto& pose = odom_->pose.pose;
  const double heading = poseYaw(pose);
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double range = scan_->ranges[i];
    if (!std::isfinite(range) || range < scan_->range_min || range >= scan_->range_max) continue;
    const double angle = heading + scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
    nearest = std::min(nearest, std::hypot(pose.position.x + range * std::cos(angle) - x,
      pose.position.y + range * std::sin(angle) - y));
  }
  return nearest;
}

bool ControlNode::trajectoryClear(const geometry_msgs::msg::Twist& command) const
{
  if (!odom_ || !map_ || !scan_) return false;
  const double start_yaw = std::atan2(2.0 * (odom_->pose.pose.orientation.w * odom_->pose.pose.orientation.z +
      odom_->pose.pose.orientation.x * odom_->pose.pose.orientation.y),
    1.0 - 2.0 * (odom_->pose.pose.orientation.y * odom_->pose.pose.orientation.y +
      odom_->pose.pose.orientation.z * odom_->pose.pose.orientation.z));
  const Pose2d start{odom_->pose.pose.position.x, odom_->pose.pose.position.y, start_yaw};
  const double horizon = std::max(collision_horizon_, control_delay_ + 0.1);
  const int samples = std::max(1, static_cast<int>(std::ceil(horizon / collision_step_)));
  for (int sample = 0; sample <= samples; ++sample) {
    const double t = horizon * static_cast<double>(sample) / samples;
    const auto predicted = integrate(start, command.linear.x, command.angular.z, t, lidar_offset_);
    if (!footprintClear(predicted.x, predicted.y, sample == 0)) return false;
  }
  return scanArcClear(odom_->pose.pose, command);
}

// Whether driving from `start` to `end` keeps everything the lidar sees off the body itself. The
// clearance circles are centred on the lidar at the front, so they say nothing about the rear.
// What is already closer than the margin may stay that close, but not come closer.
bool ControlNode::bodyClear(const Pose2d& start, const Pose2d& end) const
{
  const double cos_turn = std::cos(end.yaw - start.yaw);
  const double sin_turn = std::sin(end.yaw - start.yaw);
  const double ahead = (end.x - start.x) * std::cos(start.yaw) + (end.y - start.y) * std::sin(start.yaw);
  const double across = -(end.x - start.x) * std::sin(start.yaw) + (end.y - start.y) * std::cos(start.yaw);
  const auto gap = [this](double x, double y) {
      return std::hypot(std::max({x - body_front_, -body_rear_ - x, 0.0}),
        std::max(std::abs(y) - body_half_width_, 0.0));
    };
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double range = scan_->ranges[i];
    if (!std::isfinite(range) || range < scan_->range_min || range >= scan_->range_max) continue;
    const double angle = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
    const double x = range * std::cos(angle);
    const double y = range * std::sin(angle);
    const double after = gap(cos_turn * (x - ahead) + sin_turn * (y - across),
      -sin_turn * (x - ahead) + cos_turn * (y - across));
    if (after < collision_margin_ && after < gap(x, y) - 1e-3) return false;
  }
  return true;
}

// Picks the slow move that gains the most room without first losing any or touching anything.
bool ControlNode::recoveryCommand(geometry_msgs::msg::Twist& command) const
{
  if (!odom_ || !scan_) return false;
  static constexpr double kMoves[][2] = {{-0.25, 0.0}, {-0.25, 0.8}, {-0.25, -0.8}, {0.0, 0.8},
    {0.0, -0.8}, {0.25, 0.0}, {0.25, 0.8}, {0.25, -0.8}};
  const auto& pose = odom_->pose.pose;
  const Pose2d start{pose.position.x, pose.position.y, poseYaw(pose)};
  const double current = obstacleDistance(start.x, start.y);
  const int samples = std::max(1, static_cast<int>(std::ceil(collision_horizon_ / collision_step_)));
  double best = current + 0.01;
  bool found = false;
  for (const auto& move : kMoves) {
    double room = current;
    for (int sample = 1; sample <= samples && room >= current - 0.01; ++sample) {
      const double t = collision_horizon_ * static_cast<double>(sample) / samples;
      const auto predicted = integrate(start, move[0], move[1], t, lidar_offset_);
      room = bodyClear(start, predicted) ? obstacleDistance(predicted.x, predicted.y) : 0.0;
    }
    if (room <= best) continue;
    best = room;
    command.linear.x = move[0];
    command.angular.z = move[1];
    found = true;
  }
  return found;
}

void ControlNode::recover()
{
  geometry_msgs::msg::Twist command;
  if (!recoveryCommand(command)) { publishStop(); return; }
  if (recovery_cycles_ >= kRecoveryCycles) {
    blocked_cycles_ = 0;
    recovery_cycles_ = 0;
    turn_reversed_ = false;
    publishStop();
    return;
  }
  ++recovery_cycles_;
  previous_command_ = command;
  previous_command_time_ = std::chrono::steady_clock::now();
  cmd_pub_->publish(command);
}

void ControlNode::controlLoop()
{
  const rclcpp::Time now = get_clock()->now();
  // No path means the planner has nowhere for the robot to go, so it stays where it is. A robot
  // inside the clearance still gets a path, the one that leads it out.
  if (!odom_ || !scan_ || !map_ || !inputsFresh(now) || !control_.validPath()) {
    resetProgress();
    publishStop();
    return;
  }
  if (map_->header.frame_id.empty() ||
      (!path_frame_id_.empty() && path_frame_id_ != map_->header.frame_id) ||
      (!odom_->header.frame_id.empty() && odom_->header.frame_id != map_->header.frame_id)) {
    publishStop();
    return;
  }
  bool emergency = false;
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double angle = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
    const double range = scan_->ranges[i];
    if (std::isfinite(range) && range >= scan_->range_min && range < emergency_distance_ && std::abs(angle) < 0.65) {
      emergency = true;
      break;
    }
  }
  if (emergency) {
    ++blocked_cycles_;
    if (blocked_cycles_ < 3) publishStop();
    else recover();
    return;
  }
  auto command = control_.command(odom_->pose.pose);
  if (!std::isfinite(command.linear.x) || !std::isfinite(command.angular.z)) {
    publishStop();
    return;
  }
  // With the target behind, turning left or right is much the same distance, and picking the
  // shorter every cycle can leave the robot rocking. Commit to one way until it is blocked.
  const bool turning = command.linear.x == 0.0 && command.angular.z != 0.0;
  if (!turning) {
    turn_direction_ = 0;
    turn_reversed_ = false;
  } else if (turn_direction_ == 0) {
    turn_direction_ = command.angular.z > 0.0 ? 1 : -1;
  }
  if (turning) command.angular.z = turn_direction_ * std::abs(command.angular.z);
  const auto steady_now = std::chrono::steady_clock::now();
  double dt = 0.05;
  if (previous_command_time_.time_since_epoch().count() != 0) {
    dt = std::clamp(std::chrono::duration<double>(steady_now - previous_command_time_).count(), 0.001, 0.25);
  }
  command.linear.x = std::clamp(command.linear.x,
    previous_command_.linear.x - linear_acceleration_limit_ * dt,
    previous_command_.linear.x + linear_acceleration_limit_ * dt);
  command.angular.z = std::clamp(command.angular.z,
    previous_command_.angular.z - angular_acceleration_limit_ * dt,
    previous_command_.angular.z + angular_acceleration_limit_ * dt);
  if (std::abs(command.linear.x) < 1e-6 && std::abs(command.angular.z) < 1e-6) {
    publishStop();
    return;
  }
  if (!trajectoryClear(command)) {
    ++blocked_cycles_;
    if (blocked_cycles_ < 3) {
      publishStop();
      return;
    }
    if (turning && !turn_reversed_) {
      turn_direction_ = -turn_direction_;
      turn_reversed_ = true;
      blocked_cycles_ = 0;
      publishStop();
      return;
    }
    recover();
    return;
  }
  // After backing off there is room to try the other way round again.
  if (recovery_cycles_ > 0) turn_reversed_ = false;
  blocked_cycles_ = 0;
  recovery_cycles_ = 0;
  previous_command_ = command;
  previous_command_time_ = steady_now;
  cmd_pub_->publish(command);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
