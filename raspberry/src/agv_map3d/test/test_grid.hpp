// Test helper: a grid drawn as text, rows top to bottom as on paper (row 0 of the grid
// is the last string). '.' free, '#' wall, '?' unknown.
#pragma once

#include <string>
#include <vector>

#include "agv_common/grid.hpp"

inline agv_common::Grid grid(const std::vector<std::string> &rows, double resolution) {
  agv_common::Grid g;
  g.height = static_cast<int>(rows.size());
  g.width = static_cast<int>(rows[0].size());
  g.resolution = resolution;
  for (int r = g.height - 1; r >= 0; --r)
    for (char c : rows[r]) g.data.push_back(c == '.' ? 0 : c == '#' ? 100 : -1);
  return g;
}

// An empty rectangular room, walls all around, `w` x `h` cells.
inline agv_common::Grid room(int w, int h, double resolution) {
  std::vector<std::string> rows(h, "#" + std::string(w - 2, '.') + "#");
  rows.front() = rows.back() = std::string(w, '#');
  return grid(rows, resolution);
}
