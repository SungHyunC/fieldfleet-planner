#include <fieldfleet/planner.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using namespace fieldfleet::planner;

void require(bool condition, const char* expression, int line) {
    if (!condition) {
        throw std::runtime_error("line " + std::to_string(line) + ": " + expression);
    }
}

#define REQUIRE(...) require(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

template <class Exception, class Function>
void require_throws(Function function) {
    try {
        function();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error("expected an exception");
}

void require_failure(const PlanResult& result, PlanStatus expected) {
    REQUIRE(result.status == expected);
    REQUIRE(result.path.empty());
    REQUIRE(!result.cost_m);
}

void geometry() {
    OccupancyGrid grid(4, 3, 0.5, {-4.0, 2.0});
    REQUIRE(grid.width() == 4 && grid.height() == 3 && grid.cell_size_m() == 0.5);
    REQUIRE(grid.origin_m().x_m == -4.0 && grid.origin_m().y_m == 2.0);
    REQUIRE(grid.world_to_cell({-4.0, 2.0}) == Cell{0, 0});
    REQUIRE(grid.world_to_cell({-3.5, 2.5}) == Cell{1, 1});
    REQUIRE(grid.world_to_cell({std::nextafter(-2.0, -3.0), std::nextafter(3.5, 3.0)}) == Cell{3, 2});
    REQUIRE(!grid.world_to_cell({-2.0, 2.0}));
    REQUIRE(!grid.world_to_cell({-4.0, 3.5}));
    REQUIRE(!grid.world_to_cell({std::nextafter(-4.0, -5.0), 2.0}));
    REQUIRE(!grid.world_to_cell({-4.0, std::nextafter(2.0, 1.0)}));
    REQUIRE(!grid.world_to_cell({std::numeric_limits<double>::quiet_NaN(), 2.0}));
    REQUIRE(!grid.world_to_cell({-4.0, std::numeric_limits<double>::infinity()}));
    REQUIRE(grid.cell_center({1, 2}).x_m == -3.25);
    REQUIRE(grid.cell_center({1, 2}).y_m == 3.25);
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            REQUIRE(grid.world_to_cell(grid.cell_center({x, y})) == Cell{x, y});
        }
    }

    const OccupancyGrid decimal(10, 1, 0.1, {-0.27, -0.1});
    const double edge = std::fma(0.1, 3.0, -0.27);
    REQUIRE(decimal.world_to_cell({edge, -0.05}) == Cell{3, 0});
    REQUIRE(decimal.world_to_cell({std::nextafter(edge, -0.27), -0.05}) == Cell{2, 0});

    grid.block_rectangle({{1, 0}, {2, 2}});
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            REQUIRE(grid.is_blocked({x, y}) == (x == 1 || x == 2));
        }
    }
    grid.set_blocked({1, 0}, false);
    REQUIRE(!grid.is_blocked({1, 0}));
    grid.block_rectangle({{3, 2}, {3, 2}});
    REQUIRE(grid.is_blocked({3, 2}));
}

void validation() {
    using Invalid = std::invalid_argument;
    using Outside = std::out_of_range;
    require_throws<Invalid>([] { OccupancyGrid grid(0, 3); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, -1); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, 0.0); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, -1.0); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, std::numeric_limits<double>::infinity()); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, std::numeric_limits<double>::quiet_NaN()); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, 1.0, {1e30, 0.0}); });
    require_throws<Invalid>([] { OccupancyGrid grid(1, 1, 1.0, {0.0, std::numeric_limits<double>::infinity()}); });
    require_throws<Invalid>([] { OccupancyGrid grid(2, 1, 1e308); });
    require_throws<Invalid>([] { OccupancyGrid grid(10, 10, 1e306); });

    OccupancyGrid grid(3, 2);
    require_throws<Outside>([&] { grid.cell_center({-1, 0}); });
    require_throws<Outside>([&] { grid.is_blocked({3, 0}); });
    require_throws<Outside>([&] { grid.set_blocked({0, 2}); });
    require_throws<Outside>([&] { grid.block_rectangle({{0, 0}, {3, 1}}); });
    require_throws<Invalid>([&] { grid.block_rectangle({{2, 1}, {1, 1}}); });
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            REQUIRE(!grid.is_blocked({x, y}));
        }
    }
    require_throws<Invalid>([&] { plan(grid, {0, 0}, {2, 1}, {Connectivity::eight, -1}); });
    require_throws<Invalid>([&] { plan(grid, {0, 0}, {2, 1}, {static_cast<Connectivity>(4), 0}); });

    require_failure(plan(grid, {-1, 0}, {3, 0}), PlanStatus::invalid_start);
    require_failure(plan(grid, {0, 0}, {3, 0}), PlanStatus::invalid_goal);
    require_failure(plan_world(grid, {3.0, 0.0}, {2.1, 0.1}), PlanStatus::invalid_start);
    require_failure(plan_world(grid, {0.0, 0.0}, {2.1, 2.0}), PlanStatus::invalid_goal);
    grid.set_blocked({0, 0});
    grid.set_blocked({2, 1});
    require_failure(plan(grid, {0, 0}, {3, 0}), PlanStatus::invalid_goal);
    require_failure(plan(grid, {0, 0}, {2, 1}), PlanStatus::blocked_start);
    require_failure(plan(grid, {0, 0}, {0, 0}), PlanStatus::blocked_start);
    require_failure(plan(grid, {1, 0}, {2, 1}), PlanStatus::blocked_goal);
}

void routing() {
    const OccupancyGrid single(1, 1);
    const auto zero = plan_world(single, {0.1, 0.2}, {0.8, 0.9});
    REQUIRE(zero.status == PlanStatus::found);
    REQUIRE(zero.path == std::vector<Cell>{{0, 0}});
    REQUIRE(zero.cost_m == 0.0);

    OccupancyGrid grid(5, 3, 2.0, {-1.0, -1.0});
    grid.block_rectangle({{2, 1}, {2, 1}});
    const std::vector<Cell> southern_route{{0, 1}, {1, 1}, {1, 0}, {2, 0}, {3, 0}, {4, 0}, {4, 1}};
    const PlanOptions four{Connectivity::four, 0};
    for (int run = 0; run < 5; ++run) {
        const auto result = plan_world(grid, {0.1, 1.2}, {8.1, 1.3}, four);
        REQUIRE(result.status == PlanStatus::found);
        REQUIRE(result.path == southern_route);
        REQUIRE(result.cost_m == 12.0);
    }
    grid.block_rectangle({{2, 0}, {2, 2}});
    require_failure(plan(grid, {0, 1}, {4, 1}, four), PlanStatus::unreachable);
    require_failure(plan(grid, {0, 1}, {4, 1}), PlanStatus::unreachable);

    const OccupancyGrid line(1, 4, 0.25);
    const auto along_boundary = plan(line, {0, 0}, {0, 3});
    REQUIRE(along_boundary.path == std::vector<Cell>{{0, 0}, {0, 1}, {0, 2}, {0, 3}});
    REQUIRE(along_boundary.cost_m == 0.75);
}

void clearance() {
    OccupancyGrid grid(7, 5);
    grid.block_rectangle({{3, 1}, {3, 4}});
    REQUIRE(plan(grid, {0, 0}, {6, 0}).cost_m == 6.0);
    const PlanOptions inflated{Connectivity::eight, 1};
    require_failure(plan(grid, {0, 0}, {6, 0}, inflated), PlanStatus::unreachable);
    require_failure(plan(grid, {2, 0}, {6, 0}, inflated), PlanStatus::blocked_start);
    require_failure(plan(grid, {0, 0}, {4, 0}, inflated), PlanStatus::blocked_goal);
    REQUIRE(plan(grid, {0, 0}, {0, 4}, inflated).cost_m == 4.0);
    REQUIRE(!grid.is_blocked({2, 0}));

    const PlanOptions saturated{Connectivity::four, std::numeric_limits<int>::max()};
    require_failure(plan(grid, {0, 0}, {6, 0}, saturated), PlanStatus::blocked_start);
    REQUIRE(plan(OccupancyGrid(2, 2), {0, 0}, {1, 1}, saturated).cost_m == 2.0);
}

void corners() {
    OccupancyGrid grid(2, 2, 3.0);
    const auto direct = plan(grid, {0, 0}, {1, 1});
    REQUIRE(direct.path == std::vector<Cell>{{0, 0}, {1, 1}});
    REQUIRE(std::abs(*direct.cost_m - 3.0 * std::sqrt(2.0)) < 1e-12);
    grid.set_blocked({1, 0});
    const auto around = plan(grid, {0, 0}, {1, 1});
    REQUIRE(around.path == std::vector<Cell>{{0, 0}, {0, 1}, {1, 1}});
    REQUIRE(around.cost_m == 6.0);
    grid.set_blocked({0, 1});
    require_failure(plan(grid, {0, 0}, {1, 1}), PlanStatus::unreachable);
    grid.set_blocked({1, 0}, false);
    REQUIRE(plan(grid, {1, 1}, {0, 0}).path == std::vector<Cell>{{1, 1}, {1, 0}, {0, 0}});

    OccupancyGrid inflated(4, 3);
    inflated.set_blocked({0, 0});
    const auto inflated_corner = plan(inflated, {2, 1}, {1, 2}, {Connectivity::eight, 1});
    REQUIRE(inflated_corner.path == std::vector<Cell>{{2, 1}, {2, 2}, {1, 2}});
    REQUIRE(inflated_corner.cost_m == 2.0);
}

// Dense reference graph. The oracle scans every possible destination instead
// of sharing the production neighbor iterator, heuristic, or heap.
struct ReferenceMap {
    int width;
    int height;
    std::vector<bool> blocked;

    std::size_t index(Cell cell) const {
        return static_cast<std::size_t>(cell.y * width + cell.x);
    }

    Cell cell(std::size_t index) const {
        const int number = static_cast<int>(index);
        return {number % width, number / width};
    }

    bool free(Cell point) const {
        return point.x >= 0 && point.x < width && point.y >= 0 && point.y < height &&
               !blocked[index(point)];
    }

    double step(Cell from, Cell to, Connectivity connectivity) const {
        const int dx = std::abs(from.x - to.x);
        const int dy = std::abs(from.y - to.y);
        if (!free(to) || std::max(dx, dy) != 1) {
            return 0.0;
        }
        if (dx + dy == 1) {
            return 1.0;
        }
        if (connectivity == Connectivity::eight && free({from.x, to.y}) && free({to.x, from.y})) {
            return std::hypot(dx, dy);
        }
        return 0.0;
    }
};

double dijkstra(const ReferenceMap& map, Cell start, Cell goal, Connectivity connectivity) {
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> distances(map.blocked.size(), infinity);
    std::vector<bool> visited(map.blocked.size(), false);
    distances[map.index(start)] = 0.0;
    while (true) {
        double best_distance = infinity;
        std::size_t best = distances.size();
        for (std::size_t index = 0; index < distances.size(); ++index) {
            if (!visited[index] && distances[index] < best_distance) {
                best_distance = distances[index];
                best = index;
            }
        }
        if (best == distances.size() || best == map.index(goal)) {
            return best_distance;
        }
        visited[best] = true;
        for (std::size_t target = 0; target < distances.size(); ++target) {
            const double length = map.step(map.cell(best), map.cell(target), connectivity);
            if (length > 0.0) {
                distances[target] = std::min(distances[target], best_distance + length);
            }
        }
    }
}

PlanStatus compare_with_dijkstra(const OccupancyGrid& grid, const ReferenceMap& reference, Cell start,
                                 Cell goal, PlanOptions options) {
    const auto route = plan(grid, start, goal, options);
    if (!reference.free(start)) {
        require_failure(route, PlanStatus::blocked_start);
        return route.status;
    }
    if (!reference.free(goal)) {
        require_failure(route, PlanStatus::blocked_goal);
        return route.status;
    }
    const double optimal_cells = dijkstra(reference, start, goal, options.connectivity);
    if (!std::isfinite(optimal_cells)) {
        require_failure(route, PlanStatus::unreachable);
        return route.status;
    }
    REQUIRE(route.status == PlanStatus::found && route.cost_m && !route.path.empty());
    REQUIRE(route.path.front() == start && route.path.back() == goal);
    double path_cells = 0.0;
    std::vector<bool> seen(reference.blocked.size(), false);
    for (std::size_t index = 0; index < route.path.size(); ++index) {
        const Cell cell = route.path[index];
        REQUIRE(reference.free(cell));
        REQUIRE(!seen[reference.index(cell)]);
        seen[reference.index(cell)] = true;
        if (index > 0) {
            const double step = reference.step(route.path[index - 1], cell, options.connectivity);
            REQUIRE(step > 0.0);
            path_cells += step;
        }
    }
    REQUIRE(std::abs(path_cells - optimal_cells) < 1e-10);
    REQUIRE(std::abs(*route.cost_m - optimal_cells * grid.cell_size_m()) < 1e-10);
    return route.status;
}

void optimality() {
    constexpr int width = 14;
    constexpr int height = 11;
    for (const auto connectivity : {Connectivity::four, Connectivity::eight}) {
        int successful = 0;
        int unreachable = 0;
        int inflated_successful = 0;
        for (unsigned seed = 1; seed <= 24; ++seed) {
            std::mt19937 random(seed);
            OccupancyGrid grid(width, height, 0.75);
            std::vector<Cell> obstacles;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    if (random() % 100 < 5 + seed % 4 * 9) {
                        grid.set_blocked({x, y});
                        obstacles.push_back({x, y});
                    }
                }
            }
            for (int radius : {0, 1, 2}) {
                ReferenceMap reference{width, height, std::vector<bool>(width * height)};
                for (std::size_t index = 0; index < reference.blocked.size(); ++index) {
                    const Cell cell = reference.cell(index);
                    reference.blocked[index] = std::any_of(obstacles.begin(), obstacles.end(), [&](Cell other) {
                        return std::max(std::abs(cell.x - other.x), std::abs(cell.y - other.y)) <= radius;
                    });
                }
                for (int pair = 0; pair < 12; ++pair) {
                    const Cell start{static_cast<int>(random() % width), static_cast<int>(random() % height)};
                    const Cell goal{static_cast<int>(random() % width), static_cast<int>(random() % height)};
                    try {
                        const auto status = compare_with_dijkstra(grid, reference, start, goal,
                                                                  {connectivity, radius});
                        successful += status == PlanStatus::found;
                        unreachable += status == PlanStatus::unreachable;
                        inflated_successful += radius > 0 && status == PlanStatus::found && start != goal;
                    } catch (const std::exception& error) {
                        throw std::runtime_error("seed " + std::to_string(seed) + " radius " +
                                                 std::to_string(radius) + " pair " +
                                                 std::to_string(pair) + ": " + error.what());
                    }
                }
            }
        }
        REQUIRE(successful > 100);
        REQUIRE(unreachable > 10);
        REQUIRE(inflated_successful > 10);
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::pair<std::string_view, void (*)()> cases[] = {
        {"geometry", geometry}, {"validation", validation}, {"routing", routing},
        {"clearance", clearance}, {"corners", corners}, {"optimality", optimality},
    };
    if (argc == 2) {
        for (const auto& test_case : cases) {
            if (test_case.first == argv[1]) {
                try {
                    test_case.second();
                    return 0;
                } catch (const std::exception& error) {
                    std::cerr << test_case.first << ": " << error.what() << '\n';
                    return 1;
                }
            }
        }
    }
    std::cerr << "Expected a planner test case name\n";
    return 2;
}
