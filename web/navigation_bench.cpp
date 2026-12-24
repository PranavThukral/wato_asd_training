// How often does the robot get where it is told? Usage: navigation_bench <seed>
// Sends it to five random places in a row, starting from the Gazebo start position, and stops
// at the first one it can't reach. `make bench` runs 64 seeds.
#include <cstdio>
#include <cstdlib>
#include <random>

#include "simulation.hpp"

int main(int argc, char ** argv)
{
  constexpr int kGoals = 5;
  constexpr double kPatience = 70.0;
  Simulation simulation;
  simulation.advance(100);
  std::mt19937 generator(argc > 1 ? std::atoi(argv[1]) : 1);
  std::uniform_real_distribution<double> coordinate(-12.8, 12.8);

  int reached = 0;
  for (; reached < kGoals; ++reached) {
    double x, y;
    const auto distance = [&] { return std::hypot(x - simulation.lidarX(), y - simulation.lidarY()); };
    const auto open = [&] {
        for (const auto & shape : simulation.shapes()) {
          const double clearance = shape.radius > 0 ?
            std::hypot(x - shape.x, y - shape.y) - shape.radius :
            std::hypot(std::max(std::abs(x - shape.x) - shape.width / 2, 0.0),
              std::max(std::abs(y - shape.y) - shape.depth / 2, 0.0));
          if (clearance < 1.6) return false;
        }
        return distance() > 4.0;
      };
    do { x = coordinate(generator); y = coordinate(generator); } while (!open());

    simulation.setGoal(x, y);
    const double began = simulation.time();
    const auto arrived = [&] {
        const auto & command = simulation.command();
        return distance() < 0.35 && command.linear.x == 0 && command.angular.z == 0;
      };
    do simulation.advance(10); while (!arrived() && simulation.time() - began < kPatience);
    if (!arrived()) break;
  }
  std::printf("reached %d of %d, contacts %d\n", reached, kGoals, simulation.contacts());
}
