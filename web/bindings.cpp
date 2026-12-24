// What the web page can call. Numbers cross as plain arrays in WebAssembly memory.
#include "simulation.hpp"

#define EXPORT(name) __attribute__((export_name(#name))) name

namespace
{
Simulation * simulation = nullptr;
double state[12];
std::vector<float> points;
std::vector<float> obstacles;
}  // namespace

extern "C" {
void EXPORT(start)() { simulation = new Simulation(); }
void EXPORT(advance)(int ticks) { simulation->advance(ticks); }
void EXPORT(set_goal)(double x, double y) { simulation->setGoal(x, y); }
int EXPORT(add_box)(double x, double y, double size) { return simulation->addBox(x, y, size); }
void EXPORT(set_lidar)(int working) { simulation->setLidarWorking(working != 0); }

/// time, axle x, axle y, heading, lidar x, lidar y, speed, turn rate, contacts, path points.
const double * EXPORT(read_state)()
{
  const auto * path = simulation->path();
  const double values[] = {simulation->time(), simulation->x(), simulation->y(), simulation->yaw(),
    simulation->lidarX(), simulation->lidarY(), simulation->command().linear.x,
    simulation->command().angular.z, static_cast<double>(simulation->contacts()),
    static_cast<double>(path ? path->poses.size() : 0)};
  std::copy(std::begin(values), std::end(values), state);
  return state;
}
const float * EXPORT(read_path)()
{
  points.clear();
  if (const auto * path = simulation->path()) {
    for (const auto & waypoint : path->poses) {
      points.push_back(static_cast<float>(waypoint.pose.position.x));
      points.push_back(static_cast<float>(waypoint.pose.position.y));
    }
  }
  return points.data();
}
const std::int8_t * EXPORT(read_map)() { return simulation->map() ? simulation->map()->data.data() : nullptr; }
const float * EXPORT(read_ranges)() { return simulation->ranges().data(); }
int EXPORT(obstacle_count)() { return static_cast<int>(simulation->shapes().size()); }
const float * EXPORT(read_obstacles)()
{
  obstacles.clear();
  for (const auto & shape : simulation->shapes()) {
    for (const double value : {shape.x, shape.y, shape.width, shape.depth, shape.radius}) {
      obstacles.push_back(static_cast<float>(value));
    }
  }
  return obstacles.data();
}
}
