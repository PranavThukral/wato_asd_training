// A flat stand-in for Gazebo: the same obstacles, a 256-beam lidar and a two-wheeled robot.
// It publishes what the robot's sensors would and obeys whatever the control node commands.
#pragma once

#include <memory>
#include <vector>

#include "generated.hpp"
#include "messages.hpp"

class Simulation {
public:
  Simulation();

  /// Moves the world forward in 10 ms ticks.
  void advance(int ticks);
  void setGoal(double x, double y);
  /// Returns false when the box would land on the robot.
  bool addBox(double x, double y, double size);
  void setLidarWorking(bool working) { lidar_working_ = working; }

  double time() const;
  /// The wheel axle's centre, which the robot turns around.
  double x() const { return x_; }
  double y() const { return y_; }
  double yaw() const { return yaw_; }
  /// The nodes track the lidar, 1.3 m ahead of the axle.
  double lidarX() const;
  double lidarY() const;
  const geometry_msgs::msg::Twist & command() const { return command_; }
  const nav_msgs::msg::OccupancyGrid * map() const { return map_.get(); }
  const nav_msgs::msg::Path * path() const { return path_.get(); }
  const std::vector<float> & ranges() const { return ranges_; }
  const std::vector<Shape> & shapes() const { return shapes_; }
  /// How many times the body has started touching something.
  int contacts() const { return contacts_; }

private:
  void publishOdometry();
  void publishScan();
  double castRay(double x, double y, double angle) const;
  double bodyClearance(const Shape & shape) const;

  std::vector<Shape> shapes_;
  double x_{kStartX}, y_{kStartY}, yaw_{0};
  geometry_msgs::msg::Twist command_;
  std::vector<float> ranges_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  nav_msgs::msg::Path::SharedPtr path_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_;
  std::int64_t tick_{0};
  int contacts_{0};
  bool touching_{false};
  bool lidar_working_{true};
};
