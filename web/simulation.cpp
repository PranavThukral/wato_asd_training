#include "simulation.hpp"

#include <cstring>

int costmap_main(int, char **);
int map_memory_main(int, char **);
int planner_main(int, char **);
int control_main(int, char **);

namespace
{
// From robot_env.sdf: a 2 x 1 m chassis whose centre is 0.5 m ahead of the axle, 0.2 m wheels
// at 0.6 m either side of it, and a lidar 0.8 m ahead of the chassis centre.
constexpr double kLidarAhead = 1.3;
constexpr double kBodyBack = -0.5, kBodyFront = 1.5, kBodyHalfWidth = 0.7;
constexpr int kBeams = 256;
constexpr double kBeamSpan = 3.14159, kRangeMin = 0.08, kRangeMax = 20.0;
constexpr std::int64_t kTick = 10'000'000;
constexpr int kSensorTicks = 10;

builtin_interfaces::msg::Time stamp()
{
  return {static_cast<std::int32_t>(shim::now_ns / 1'000'000'000),
    static_cast<std::uint32_t>(shim::now_ns % 1'000'000'000)};
}
}  // namespace

bool rclcpp::graph::parameter(const std::string & node, const std::string & name, double & value)
{
  for (const auto & parameter : kParameters) {
    if (node == parameter.node && name == parameter.name) {
      value = parameter.value;
      return true;
    }
  }
  return false;
}

Simulation::Simulation() : shapes_(std::begin(kWorld), std::end(kWorld)), ranges_(kBeams)
{
  // A stamp of zero means "never received" to the nodes, so time starts at one second.
  shim::now_ns = 1'000'000'000;
  node_ = std::make_shared<rclcpp::Node>("simulation");
  odometry_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom/filtered", 10);
  scan_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("/lidar", 10);
  goal_ = node_->create_publisher<geometry_msgs::msg::PointStamped>("/goal_point", 10);
  node_->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
    [this](std::shared_ptr<geometry_msgs::msg::Twist> twist) { command_ = *twist; });
  node_->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", 10,
    [this](nav_msgs::msg::OccupancyGrid::SharedPtr map) { map_ = std::move(map); });
  node_->create_subscription<nav_msgs::msg::Path>("/path", 10,
    [this](nav_msgs::msg::Path::SharedPtr path) { path_ = std::move(path); });
  costmap_main(0, nullptr);
  map_memory_main(0, nullptr);
  planner_main(0, nullptr);
  control_main(0, nullptr);
}

double Simulation::time() const { return static_cast<double>(shim::now_ns) * 1e-9 - 1.0; }
double Simulation::lidarX() const { return x_ + kLidarAhead * std::cos(yaw_); }
double Simulation::lidarY() const { return y_ + kLidarAhead * std::sin(yaw_); }

void Simulation::setGoal(double x, double y)
{
  geometry_msgs::msg::PointStamped goal;
  goal.header.stamp = stamp();
  goal.header.frame_id = "sim_world";
  goal.point.x = x;
  goal.point.y = y;
  goal_->publish(goal);
}

/// Distance between the body rectangle and a shape; zero or less means they touch.
double Simulation::bodyClearance(const Shape & shape) const
{
  double nearest = std::numeric_limits<double>::infinity();
  const auto outside = [&shape](double px, double py) {
      if (shape.radius > 0) return std::hypot(px - shape.x, py - shape.y) - shape.radius;
      const double dx = std::abs(px - shape.x) - shape.width / 2;
      const double dy = std::abs(py - shape.y) - shape.depth / 2;
      return dx <= 0 && dy <= 0 ? std::max(dx, dy) : std::hypot(std::max(dx, 0.0), std::max(dy, 0.0));
    };
  // The outline sampled every 5 cm is finer than anything in the world.
  for (double along = kBodyBack; along <= kBodyFront + 1e-9; along += 0.05) {
    for (double across = -kBodyHalfWidth; across <= kBodyHalfWidth + 1e-9; across += 0.05) {
      const bool edge = along < kBodyBack + 0.03 || along > kBodyFront - 0.03 ||
        std::abs(across) > kBodyHalfWidth - 0.03;
      if (!edge) continue;
      nearest = std::min(nearest, outside(x_ + along * std::cos(yaw_) - across * std::sin(yaw_),
        y_ + along * std::sin(yaw_) + across * std::cos(yaw_)));
    }
  }
  return nearest;
}

bool Simulation::addBox(double x, double y, double size)
{
  const Shape box{x, y, size, size, 0.0};
  const double ahead = (x - x_) * std::cos(yaw_) + (y - y_) * std::sin(yaw_);
  const double across = -(x - x_) * std::sin(yaw_) + (y - y_) * std::cos(yaw_);
  const bool under = ahead > kBodyBack && ahead < kBodyFront && std::abs(across) < kBodyHalfWidth;
  if (under || bodyClearance(box) < 0.3) return false;
  shapes_.push_back(box);
  return true;
}

double Simulation::castRay(double x, double y, double angle) const
{
  const double dx = std::cos(angle), dy = std::sin(angle);
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto & shape : shapes_) {
    const double ox = x - shape.x, oy = y - shape.y;
    if (shape.radius > 0) {
      const double b = ox * dx + oy * dy;
      const double inside = b * b - (ox * ox + oy * oy - shape.radius * shape.radius);
      if (inside >= 0 && -b - std::sqrt(inside) > 0) nearest = std::min(nearest, -b - std::sqrt(inside));
      continue;
    }
    double enter = -std::numeric_limits<double>::infinity(), leave = -enter;
    for (const auto & [origin, direction, half] :
      {std::array{ox, dx, shape.width / 2}, std::array{oy, dy, shape.depth / 2}})
    {
      if (std::abs(direction) < 1e-12) {
        if (std::abs(origin) > half) leave = -1;
        continue;
      }
      const double first = (-half - origin) / direction, second = (half - origin) / direction;
      enter = std::max(enter, std::min(first, second));
      leave = std::min(leave, std::max(first, second));
    }
    if (enter > 0 && enter <= leave) nearest = std::min(nearest, enter);
  }
  return nearest;
}

void Simulation::publishOdometry()
{
  nav_msgs::msg::Odometry odometry;
  odometry.header.stamp = stamp();
  odometry.header.frame_id = "sim_world";
  odometry.child_frame_id = "robot/chassis/lidar";
  odometry.pose.pose.position.x = lidarX();
  odometry.pose.pose.position.y = lidarY();
  odometry.pose.pose.orientation.z = std::sin(yaw_ / 2);
  odometry.pose.pose.orientation.w = std::cos(yaw_ / 2);
  odometry_->publish(odometry);
}

void Simulation::publishScan()
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp = stamp();
  scan.header.frame_id = "robot/chassis/lidar";
  scan.angle_min = -kBeamSpan;
  scan.angle_max = kBeamSpan;
  scan.angle_increment = 2 * kBeamSpan / (kBeams - 1);
  scan.range_min = kRangeMin;
  scan.range_max = kRangeMax;
  for (int beam = 0; beam < kBeams; ++beam) {
    const double range = castRay(lidarX(), lidarY(),
      yaw_ + scan.angle_min + beam * static_cast<double>(scan.angle_increment));
    // Beyond its reach, Gazebo's lidar reports infinity.
    ranges_[beam] = range > kRangeMax ? std::numeric_limits<float>::infinity() : range;
  }
  scan.ranges = ranges_;
  scan_->publish(scan);
}

void Simulation::advance(int ticks)
{
  for (int i = 0; i < ticks; ++i) {
    const double dt = static_cast<double>(kTick) * 1e-9;
    shim::now_ns += kTick;
    // Halfway heading keeps an arc round at this step size.
    const double heading = yaw_ + command_.angular.z * dt / 2;
    x_ += command_.linear.x * std::cos(heading) * dt;
    y_ += command_.linear.x * std::sin(heading) * dt;
    yaw_ = std::remainder(yaw_ + command_.angular.z * dt, 2 * 3.14159265358979323846);
    if (tick_++ % kSensorTicks == 0) {
      publishOdometry();
      if (lidar_working_) publishScan();
      const bool touching = std::any_of(shapes_.begin(), shapes_.end(),
        [this](const Shape & shape) { return bodyClearance(shape) <= 0; });
      contacts_ += touching && !touching_;
      touching_ = touching;
    }
    for (const auto & timer : rclcpp::graph::timers()) timer->fire_if_due();
  }
}
