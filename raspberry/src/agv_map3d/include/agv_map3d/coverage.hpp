// What the Kinect has seen of the house, and where to look next. No ROS.
//
// Targets come from the 2D map: the surfaces of walls and furniture (occupied cells
// that touch free space) and the floor (free cells, on a coarser lattice). A target
// is seen from a view (robot position + heading) when it is inside the camera's
// horizontal field of view, in the range band of its kind (the Kinect v1 measures
// surfaces from 0.5 m, but the floor only from ~1.3 m, where the angle is not too
// grazing), and nothing occupied or unknown is in between on the map.
//
// The next view is the free spot and heading that sees the most targets not seen
// yet, for the way to get there: score = gain / (1 + distance_weight * distance).
#pragma once

#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "agv_common/grid.hpp"

namespace agv_map3d {

using agv_common::Grid;
using agv_common::Point;
using agv_common::Robot;
using agv_common::distance;

struct CameraModel {
  double fov = 0.995;          // rad, horizontal field of view (57 deg)
  double surface_min = 0.5;    // m, walls and furniture
  double surface_max = 3.0;
  double floor_min = 1.3;      // m, floor: closer it is seen too grazing to give depth
  double floor_max = 3.5;
};

enum class Kind { Surface, Floor };

struct Target {
  int cell;    // index in the map it was made from
  Kind kind;
  Point p;     // world position of the cell centre
};

// Surfaces: occupied cells with a free 4-neighbour. Floor: free cells whose row and
// column are multiples of floor_stride (every cell is not needed to cover the floor).
std::vector<Target> make_targets(const Grid &map, int floor_stride);

// True if the camera at `view` sees target t on `map`.
bool sees(const Grid &map, const Robot &view, const Target &t, const CameraModel &cam);

// What has been seen, remembered by world position so that it survives the map
// growing or shifting its origin while the robot drives.
class Coverage {
 public:
  explicit Coverage(double resolution) : resolution_(resolution) {}

  // Marks the targets seen from `view`; returns how many were new.
  int observe(const Grid &map, const std::vector<Target> &targets, const Robot &view, const CameraModel &cam);

  bool seen(const Point &p) const { return seen_.count(key(p)) > 0; }

  // Share of the targets of each kind already seen (1 if there are none).
  double ratio(const std::vector<Target> &targets, Kind kind) const;

  // Targets not seen yet that `view` would see; floor targets count floor_weight each.
  double gain(const Grid &map, const std::vector<Target> &targets, const Robot &view, const CameraModel &cam,
              double floor_weight) const;

 private:
  std::pair<long, long> key(const Point &p) const;
  double resolution_;
  std::set<std::pair<long, long>> seen_;
};

struct ViewParams {
  double spacing = 0.25;         // m, candidate positions on this lattice
  int headings = 8;              // candidate headings per position
  int max_cost = 85;             // candidate cost on the global costmap (0..100; 99 = touching)
  double distance_weight = 0.5;  // 1/m
  double floor_weight = 0.5;     // a floor target counts this much against a surface one
  double min_gain = 10;          // below this a view is not worth driving to
  double blacklist_radius = 0.3; // m, around views Nav2 could not reach
};

struct View {
  Robot pose;
  double gain;
  double score;
};

// Best next view, or none if no reachable view gains at least min_gain.
std::optional<View> next_view(const Grid &map, const Grid &costmap, const Robot &robot,
                              const std::vector<Target> &targets, const Coverage &coverage,
                              const CameraModel &cam, const ViewParams &p, const std::vector<Point> &blacklist);

}  // namespace agv_map3d
