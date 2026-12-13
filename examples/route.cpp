#include <fieldfleet/planner.hpp>

#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

int main() {
    using namespace fieldfleet::planner;

    OccupancyGrid grid(9, 7, 2.0, {-10.0, -6.0});
    grid.block_rectangle({{3, 2}, {5, 4}});
    const auto route = plan_world(grid, {-7.0, 1.0}, {5.0, 1.0});
    if (route.status != PlanStatus::found) {
        std::cerr << "Expected a route around the no-fly zone\n";
        return 1;
    }

    std::vector<std::string> map(grid.height(), std::string(grid.width(), '.'));
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            if (grid.is_blocked({x, y})) {
                map[y][x] = '#';
            }
        }
    }
    for (const Cell cell : route.path) {
        map[cell.y][cell.x] = '*';
    }
    const Cell start = route.path.front();
    const Cell goal = route.path.back();
    map[start.y][start.x] = 'S';
    map[goal.y][goal.x] = 'G';
    for (auto row = map.crbegin(); row != map.crend(); ++row) {
        std::cout << *row << '\n';
    }
    std::cout << "Route:";
    for (const Cell cell : route.path) {
        std::cout << " (" << cell.x << ',' << cell.y << ')';
    }
    std::cout << "\nCost: " << std::fixed << std::setprecision(3) << *route.cost_m << " m\n";
}
