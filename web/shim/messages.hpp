// The fields of the ROS messages these nodes read and write, with ROS's names and defaults.
#pragma once

#include "rclcpp/rclcpp.hpp"

#define SHIM_POINTERS(Type) \
  using SharedPtr = std::shared_ptr<Type>; \
  using ConstSharedPtr = std::shared_ptr<const Type>

namespace geometry_msgs::msg
{
struct Point { double x{0}, y{0}, z{0}; };
struct Vector3 { double x{0}, y{0}, z{0}; };
struct Quaternion { double x{0}, y{0}, z{0}, w{1}; };
struct Pose { Point position; Quaternion orientation; };
struct Twist { Vector3 linear, angular; };
struct PointStamped { std_msgs::msg::Header header; Point point; SHIM_POINTERS(PointStamped); };
struct PoseStamped { std_msgs::msg::Header header; Pose pose; SHIM_POINTERS(PoseStamped); };
struct PoseWithCovariance { Pose pose; };
struct TwistWithCovariance { Twist twist; };
}  // namespace geometry_msgs::msg

namespace nav_msgs::msg
{
struct MapMetaData {
  float resolution{0};
  std::uint32_t width{0}, height{0};
  geometry_msgs::msg::Pose origin;
};
struct OccupancyGrid {
  std_msgs::msg::Header header;
  MapMetaData info;
  std::vector<std::int8_t> data;
  SHIM_POINTERS(OccupancyGrid);
};
struct Path {
  std_msgs::msg::Header header;
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  SHIM_POINTERS(Path);
};
struct Odometry {
  std_msgs::msg::Header header;
  std::string child_frame_id;
  geometry_msgs::msg::PoseWithCovariance pose;
  geometry_msgs::msg::TwistWithCovariance twist;
  SHIM_POINTERS(Odometry);
};
}  // namespace nav_msgs::msg

namespace sensor_msgs::msg
{
struct LaserScan {
  std_msgs::msg::Header header;
  float angle_min{0}, angle_max{0}, angle_increment{0};
  float range_min{0}, range_max{0};
  std::vector<float> ranges;
  SHIM_POINTERS(LaserScan);
};
}  // namespace sensor_msgs::msg
