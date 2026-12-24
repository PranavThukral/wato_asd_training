// Drives the four real nodes through the Gazebo world and checks what the robot does.
#include <cstdio>
#include <cstdlib>

#include "costmap_core.hpp"
#include "planner_core.hpp"
#include "simulation.hpp"

namespace
{
int failures = 0;
void check(bool passed, const char * what)
{
  std::printf("%s  %s\n", passed ? "ok  " : "FAIL", what);
  failures += !passed;
}

struct Outcome {
  bool arrived;
  double seconds;
  double error;
  int contacts;
};

Outcome drive(Simulation & simulation, double x, double y, double limit)
{
  const double began = simulation.time();
  const int before = simulation.contacts();
  const auto error = [&] { return std::hypot(simulation.lidarX() - x, simulation.lidarY() - y); };
  simulation.setGoal(x, y);
  while (simulation.time() - began < limit) {
    simulation.advance(10);
    const auto & command = simulation.command();
    if (error() < 0.35 && command.linear.x == 0 && command.angular.z == 0) break;
  }
  return {error() < 0.35, simulation.time() - began, error(), simulation.contacts() - before};
}

nav_msgs::msg::OccupancyGrid emptyMap(int size)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.resolution = 1.0F;
  map.info.width = map.info.height = size;
  map.data.assign(size * size, 0);
  return map;
}

void testPlannerCore()
{
  robot::PlannerCore planner{rclcpp::Logger()};
  planner.configure(0.0, 1.5, 0.2);
  nav_msgs::msg::Path path;

  auto map = emptyMap(7);
  check(planner.plan(0.5, 0.5, 6.5, 6.5, map, path) && path.poses.size() == 7,
    "planner takes the diagonal across open space");

  // Two obstacles touching at a corner leave no gap a robot could pass through.
  map = emptyMap(3);
  map.data = {0, 100, 100, 100, 0, 0, 100, 0, 0};
  check(!planner.plan(0.5, 0.5, 2.5, 2.5, map, path), "planner refuses to squeeze between two corners");

  // Row 1 unknown, row 2 known free. Going round costs less than going straight.
  map = emptyMap(5);
  std::fill(map.data.begin(), map.data.end(), 100);
  for (int x = 0; x < 5; ++x) { map.data[5 + x] = -1; map.data[10 + x] = 0; }
  const bool planned = planner.plan(0.5, 1.5, 4.5, 1.5, map, path);
  int seen = 0;
  for (const auto & waypoint : path.poses) seen += waypoint.pose.position.y > 2.0;
  check(planned && seen >= 3, "planner prefers space it has seen to space it hasn't");

  check(!planner.plan(0.5, 1.5, 9.0, 1.5, map, path) && path.poses.empty(),
    "planner gives no path to a goal off the map");

  // A wall along x = 0 with 2 m of clearance. The robot starts 1 m from it.
  planner.configure(2.0, 1.5, 0.2);
  map = emptyMap(20);
  for (int y = 0; y < 20; ++y) map.data[y * 20] = 100;
  const bool escaped = planner.plan(1.5, 8.5, 10.5, 12.5, map, path);
  int inside = 0;
  for (const auto & waypoint : path.poses) inside += waypoint.pose.position.x < 3.0;
  check(escaped && inside <= 2, "planner leads a robot out of the clearance by a short way");
  check(!planner.plan(10.5, 8.5, 1.5, 12.5, map, path), "planner never leads one in");

  // Walled into a corner whose only way out is between two posts that touch diagonally.
  planner.configure(1.0, 1.5, 0.2);
  map = emptyMap(20);
  for (int i = 0; i <= 10; ++i) map.data[10 * 20 + i] = 100;
  for (int i = 0; i <= 9; ++i) map.data[i * 20 + 11] = 100;
  check(!planner.plan(10.5, 9.5, 15.5, 15.5, map, path),
    "planner doesn't leave between two obstacles that touch at a corner");
}

void testCostmapCore()
{
  robot::CostmapCore costmap{rclcpp::Logger()};
  costmap.configure(0.1, 100, 100, -5.0, -5.0);
  sensor_msgs::msg::LaserScan scan;
  scan.angle_increment = 0.1F;
  scan.range_min = 0.1F;
  scan.range_max = 20.0F;
  scan.ranges = {2.05F, std::numeric_limits<float>::quiet_NaN()};
  const auto grid = costmap.build(scan);
  const auto at = [&grid](double x, double y) {
      return grid.data[static_cast<int>((y + 5) * 10) * 100 + static_cast<int>((x + 5) * 10)];
    };
  check(at(2.05, 0.05) == 100 && at(1.05, 0.05) == 0 && at(3.05, 0.05) == -1,
    "costmap marks the hit, clears the way to it and leaves the space behind unknown");

  // The second beam points 0.1 rad to the left. As NaN it says nothing; with a range it clears.
  const auto clear_left = [&at] { return at(1.95, 0.25) == 0; };
  const bool ignored = !clear_left();
  scan.ranges[1] = 2.55F;
  const auto seen = costmap.build(scan);
  check(ignored && seen.data[52 * 100 + 69] == 0, "costmap ignores an invalid beam and uses a valid one");
}
}  // namespace

int main()
{
  testPlannerCore();
  testCostmapCore();

  Simulation simulation;
  simulation.advance(100);
  check(simulation.command().linear.x == 0, "robot waits for a goal");

  const double goals[][2] = {{5, 0}, {11, 9}, {-2, 10}, {-11, 0}, {-3, -11}, {11, -11}, {0, 5}};
  for (const auto & [x, y] : goals) {
    const auto outcome = drive(simulation, x, y, 90);
    char label[120];
    std::snprintf(label, sizeof label, "reaches (%g, %g) without touching anything: %.1f s, %.2f m off, %d contacts",
      x, y, outcome.seconds, outcome.error, outcome.contacts);
    check(outcome.arrived && outcome.contacts == 0, label);
  }

  const double held_x = simulation.lidarX(), held_y = simulation.lidarY();
  const auto refused = drive(simulation, 7, -6, 10);
  check(!refused.arrived && std::hypot(simulation.lidarX() - held_x, simulation.lidarY() - held_y) < 0.05,
    "stays still when the goal is inside an obstacle");

  simulation.setGoal(-11, 0);
  simulation.advance(300);
  const bool moving = simulation.command().linear.x > 0.3;
  simulation.setLidarWorking(false);
  simulation.advance(150);
  check(moving && simulation.command().linear.x == 0, "stops within 1.5 s of losing the lidar");
  simulation.setLidarWorking(true);
  check(drive(simulation, -11, 0, 60).arrived, "carries on once the lidar is back");

  // The straight line east along y = -4 is open until a box lands on it.
  drive(simulation, -11, -4, 60);
  simulation.setGoal(3, -5);
  simulation.advance(100);
  check(simulation.addBox(-3.5, -4.5, 1.0), "a box can be dropped ahead of the robot");
  check(!simulation.addBox(simulation.x(), simulation.y(), 1.0), "but not on top of it");
  const auto detour = drive(simulation, 3, -5, 60);
  char label[120];
  std::snprintf(label, sizeof label, "drives round the new box: %.1f s, %d contacts", detour.seconds, detour.contacts);
  check(detour.arrived && detour.contacts == 0, label);

  // Boxed in front and back, the only moves with more room are towards one box or the other.
  // Asked again and again, the robot may shuffle between them but must not reach either.
  const auto boxIn = [&simulation](double side) {
      const double yaw = simulation.yaw();
      double along = side;
      while (!simulation.addBox(simulation.x() + (0.5 + along) * std::cos(yaw),
        simulation.y() + (0.5 + along) * std::sin(yaw), 1.0)) along += side > 0 ? 0.02 : -0.02;
    };
  boxIn(1.0);
  boxIn(-1.0);
  const int before = simulation.contacts();
  for (const double goal : {11.0, -11.0, 11.0}) drive(simulation, goal, 0, 20);
  std::snprintf(label, sizeof label, "never backs into a box it can see behind it: %d contacts",
    simulation.contacts() - before);
  check(simulation.contacts() == before, label);

  std::printf(failures ? "\n%d failed\n" : "\nall passed\n", failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
