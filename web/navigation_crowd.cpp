// Does the robot touch things when it is hemmed in? Usage: navigation_crowd <seed>
// Sends it to four random places, dropping two boxes close to it after each, and counts what it
// touches. Getting there hardly matters: most of the places can't be reached.
#include <cstdio>
#include <cstdlib>
#include <random>

#include "simulation.hpp"

int main(int argc, char ** argv)
{
  Simulation simulation;
  simulation.advance(100);
  std::mt19937 generator(argc > 1 ? std::atoi(argv[1]) : 1);
  std::uniform_real_distribution<double> coordinate(-12, 12), direction(-3.1416, 3.1416), size(0.4, 1.2);

  for (int goal = 0; goal < 4; ++goal) {
    const double x = coordinate(generator), y = coordinate(generator);
    const double began = simulation.time();
    simulation.setGoal(x, y);
    const auto arrived = [&] {
        return std::hypot(x - simulation.lidarX(), y - simulation.lidarY()) < 0.35 &&
          simulation.command().linear.x == 0;
      };
    do simulation.advance(10); while (!arrived() && simulation.time() - began < 25);

    // As near as the simulation allows, which is 0.3 m from the body, on any side of it.
    for (int box = 0; box < 2; ++box) {
      const double angle = direction(generator), width = size(generator);
      const double middle_x = simulation.x() + 0.5 * std::cos(simulation.yaw());
      const double middle_y = simulation.y() + 0.5 * std::sin(simulation.yaw());
      double away = 0.6;
      while (away < 6 && !simulation.addBox(middle_x + away * std::cos(angle),
        middle_y + away * std::sin(angle), width)) away += 0.03;
    }
  }
  std::printf("contacts %d\n", simulation.contacts());
}
