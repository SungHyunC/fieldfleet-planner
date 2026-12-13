# FieldFleet Planner

FieldFleet Planner is a dependency-free C++17 library for routing across a synthetic survey grid. It uses deterministic A* to find a shortest legal route around blocked cells. In the example below, the 2 m grid turns a direct line through a rectangular no-fly zone into a 17.657 m route around its south side.

Watch the planned survey and home routes use the southern corridor around the marked no-fly zone.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

```text
.........
.........
...###...
.S.###.G.
..*###.*.
..*****..
.........
```

North is up and east is right. `S` and `G` mark the endpoints, `#` marks the blocked zone, `*` marks intermediate route cells, and `.` marks unused free cells.

## Quick start

Use CMake 3.16 or later and a C++17 compiler. These commands use a single-configuration generator such as Unix Makefiles or Ninja. Builds and tests can run offline after cloning.

```sh
git clone https://github.com/SungHyunC/fieldfleet-planner.git
cd fieldfleet-planner
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./build/fieldfleet_planner_example
cmake -E chdir build ctest -C Release --output-on-failure
```

With the Visual Studio generator, run `.\build\Release\fieldfleet_planner_example.exe` after the build. The example prints the map above followed by the route and cost shown below. CTest reports six passing test groups.

```text
Route: (1,3) (2,2) (2,1) (3,1) (4,1) (5,1) (6,1) (7,2) (7,3)
Cost: 17.657 m
```

## Integrate the library

Add the checkout to your parent project and link `fieldfleet::planner`. The build target is `fieldfleet_planner`. Standalone builds enable `FIELDFLEET_PLANNER_BUILD_TESTS` and `FIELDFLEET_PLANNER_BUILD_EXAMPLES` by default. Both default to `OFF` under `add_subdirectory` and can be overridden independently.

```cmake
add_subdirectory(external/fieldfleet-planner)
add_executable(survey_scenario main.cpp)
target_link_libraries(survey_scenario PRIVATE fieldfleet::planner)
```

The public header is `<fieldfleet/planner.hpp>`. Construct an `OccupancyGrid`, mark blocked cells, and call `plan` with cell indices or `plan_world` with local metre coordinates. `cell_center` converts each returned cell into a world waypoint. [Complete runnable example](examples/route.cpp)

```cpp
#include <fieldfleet/planner.hpp>

int main() {
    using namespace fieldfleet::planner;
    OccupancyGrid grid(9, 7, 2.0, {-10.0, -6.0});
    grid.block_rectangle({{3, 2}, {5, 4}});
    const auto result = plan_world(grid, {-7.0, 1.0}, {5.0, 1.0});
    return result.status == PlanStatus::found ? 0 : 1;
}
```

The integrated FieldFleet scenario combines planning with simulation and the other modules. [FieldFleet Scenarios](https://github.com/SungHyunC/fieldfleet-scenarios)

## Coordinates and input contract

- Cells are zero-based `(x, y)`. The planner uses local Cartesian metres with `+x` east and `+y` north. `origin_m` is the southwest **edge** of cell `(0, 0)`. For scale `s`, the cell center is `origin_m + s * (x + 0.5, y + 0.5)`, and the world domain on each axis is half-open from the origin through `origin + s * dimension`. Interior edges belong to the higher-index cell. A raster with row zero at the top converts by `y = height - 1 - row`.
- FieldFleet uses `+z` up, time in seconds, yaw in radians counterclockwise from `+x`, and zero-based integer IDs for drones and survey tasks. The planner takes only horizontal geometry. The caller supplies the local frame and owns altitude, timing and IDs. A caller deriving a heading from consecutive waypoints can use `atan2(delta_y, delta_x)` for a nonzero displacement.
- `block_rectangle` fills both bounds inclusively, and `set_blocked` edits an individual cell. Nonpositive dimensions, nonfinite or nonpositive scale, unsupported world extents, inverted rectangle bounds and invalid plan options raise `std::invalid_argument`. Cell and rectangle access outside the grid raises `std::out_of_range`. Rectangles are validated before mutation. Grid construction requires enough floating-point spacing to resolve cell centers and a representable upper bound on route costs.
- `world_to_cell` returns `std::nullopt` for nonfinite or out-of-bounds points. `plan` and `plan_world` check start bounds, goal bounds, start occupancy and goal occupancy in that order. Statuses distinguish `invalid_start`, `invalid_goal`, `blocked_start`, `blocked_goal` and `unreachable`. Every failure has an empty path and no cost. A successful route includes both endpoints, with a one-cell path and zero cost when a free start equals the goal. `plan_world` snaps inputs to their containing cells, so cost measures travel between cell centers.

## Search and clearance

Eight-neighbor routing is the default. Each cardinal step costs one cell size and each diagonal costs `sqrt(2)` cell sizes. A diagonal requires its destination and both adjacent cardinal cells to be free. Four-neighbor routing is available with `PlanOptions{Connectivity::four, 0}`. The octile heuristic for eight neighbors and the Manhattan heuristic for four neighbors give lower bounds by measuring the shortest route on an unobstructed grid. Blocking cells and restricting diagonals can only raise that cost.

The queue orders equal-cost estimates by smaller remaining heuristic, then lower row-major index `y * width + x`. A fixed neighbor order and retention of the first predecessor at equal travel cost complete the tie rule. Cardinal and diagonal counts give paths with the same step composition the same computed length even when the step order differs.

The optional `clearance_cells` inflates occupied cells by a square of that radius in grid coordinates. For example, one cell of clearance blocks the eight cells adjacent to an occupied cell as well. Inflation uses a summed-area table, so testing the neighborhood of a cell takes constant time after a full-grid pass. The exterior clips inflation at the grid boundary. Clearance also affects endpoint and diagonal checks.

The model uses a static 2D grid and returns a discrete path. Resolution trades route detail for grid storage and search work. Square clearance operates on the occupancy mask, and diagonals follow the cell adjacency rule. Continuous geometry, vehicle dynamics, altitude changes and temporal or multi-vehicle conflicts are outside this module's scope. Replan after changing the occupancy grid.

## Verification

The Release tests exercise coordinate boundaries and round trips, endpoint precedence, deterministic detours, single-cell routes, unreachable goals, saturated clearance and blocked diagonal corners. A separate dense Dijkstra implementation compares optimal costs across 24 seeded grids, both connectivity modes and three clearance radii. Each successful path is also checked step by step against the reference occupancy and diagonal rule. Test assertions remain active in Release. GitHub Actions runs the suite and the example, then builds a parent project against the library with the default subproject options. [Tests](tests/planner_tests.cpp) · [CI workflow](.github/workflows/ci.yml)
