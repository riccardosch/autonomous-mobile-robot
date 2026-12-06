# agv_common

Types shared by the skills, without ROS, header only: [grid.hpp](include/agv_common/grid.hpp) (`Grid`: an `OccupancyGrid` as plain data, with cell ↔ world conversions; `Point`; `Robot`; `distance`).

Used by [agv_explore](../agv_explore/) and [agv_map3d](../agv_map3d/). In CMake: `find_package(agv_common REQUIRED)` and `target_link_libraries(<target> agv_common::agv_common)`.
