// Basic types shared by the AGV skills, without ROS: an occupancy grid (as on /map
// or a Nav2 costmap), a point, a robot pose. Header only.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

namespace agv_common {

struct Point { double x, y; };

struct Robot { double x, y, yaw; };

inline double distance(const Point &a, const Point &b) { return std::hypot(a.x - b.x, a.y - b.y); }

// An OccupancyGrid without ROS, not rotated (slam_toolbox maps and Nav2 costmaps are not).
struct Grid {
  int width = 0, height = 0;
  double resolution = 0.05;           // m per cell
  double origin_x = 0, origin_y = 0;  // world position of cell (0, 0)'s corner
  std::vector<int8_t> data;           // row-major from origin: -1 unknown, 0..100

  bool free(int i) const { return data[i] >= 0 && data[i] < 50; }
  bool occupied(int i) const { return data[i] >= 50; }
  bool unknown(int i) const { return data[i] < 0; }
  double x(int i) const { return origin_x + (i % width + 0.5) * resolution; }
  double y(int i) const { return origin_y + (i / width + 0.5) * resolution; }
  Point point(int i) const { return {x(i), y(i)}; }

  // Cell index of the world point (x, y), or -1 outside the grid.
  int index(double wx, double wy) const {
    const int c = static_cast<int>(std::floor((wx - origin_x) / resolution));
    const int r = static_cast<int>(std::floor((wy - origin_y) / resolution));
    if (c < 0 || r < 0 || c >= width || r >= height) return -1;
    return r * width + c;
  }
};

}  // namespace agv_common
