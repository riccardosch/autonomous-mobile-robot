#include "agv_map3d/coverage.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace agv_map3d {

namespace {
constexpr double kPi = 3.14159265358979323846;

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Nothing occupied or unknown on the cells strictly between from and to (Bresenham).
bool line_clear(const Grid &map, int from, int to) {
  int x0 = from % map.width, y0 = from / map.width;
  const int x1 = to % map.width, y1 = to / map.width;
  const int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (true) {
    const int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
    if (x0 == x1 && y0 == y1) return true;
    const int i = y0 * map.width + x0;
    if (!map.free(i)) return false;
  }
}
}  // namespace

std::vector<Target> make_targets(const Grid &map, int floor_stride) {
  std::vector<Target> out;
  const int stride = std::max(1, floor_stride);
  for (int r = 0; r < map.height; ++r)
    for (int c = 0; c < map.width; ++c) {
      const int i = r * map.width + c;
      if (map.occupied(i)) {
        const bool faces_free = (c > 0 && map.free(i - 1)) || (c + 1 < map.width && map.free(i + 1)) ||
                                (r > 0 && map.free(i - map.width)) || (r + 1 < map.height && map.free(i + map.width));
        if (faces_free) out.push_back({i, Kind::Surface, map.point(i)});
      } else if (map.free(i) && r % stride == 0 && c % stride == 0) {
        out.push_back({i, Kind::Floor, map.point(i)});
      }
    }
  return out;
}

bool sees(const Grid &map, const Robot &view, const Target &t, const CameraModel &cam) {
  const double d = distance({view.x, view.y}, t.p);
  const bool surface = t.kind == Kind::Surface;
  if (d < (surface ? cam.surface_min : cam.floor_min) || d > (surface ? cam.surface_max : cam.floor_max))
    return false;
  if (std::fabs(wrap(std::atan2(t.p.y - view.y, t.p.x - view.x) - view.yaw)) > cam.fov / 2) return false;
  const int from = map.index(view.x, view.y);
  return from >= 0 && t.cell >= 0 && t.cell < map.width * map.height && line_clear(map, from, t.cell);
}

std::pair<long, long> Coverage::key(const Point &p) const {
  return {std::lround(p.x / resolution_), std::lround(p.y / resolution_)};
}

int Coverage::observe(const Grid &map, const std::vector<Target> &targets, const Robot &view,
                      const CameraModel &cam) {
  int fresh = 0;
  for (const auto &t : targets)
    if (sees(map, view, t, cam) && seen_.insert(key(t.p)).second) ++fresh;
  return fresh;
}

double Coverage::ratio(const std::vector<Target> &targets, Kind kind) const {
  int all = 0, done = 0;
  for (const auto &t : targets)
    if (t.kind == kind) { ++all; done += seen(t.p) ? 1 : 0; }
  return all ? static_cast<double>(done) / all : 1.0;
}

double Coverage::gain(const Grid &map, const std::vector<Target> &targets, const Robot &view,
                      const CameraModel &cam, double floor_weight) const {
  double g = 0;
  for (const auto &t : targets)
    if (!seen(t.p) && sees(map, view, t, cam)) g += t.kind == Kind::Surface ? 1.0 : floor_weight;
  return g;
}

std::optional<View> next_view(const Grid &map, const Grid &costmap, const Robot &robot,
                              const std::vector<Target> &targets, const Coverage &coverage,
                              const CameraModel &cam, const ViewParams &p, const std::vector<Point> &blacklist) {
  // Only targets not seen yet matter; keep them close at hand.
  std::vector<Target> open;
  for (const auto &t : targets)
    if (!coverage.seen(t.p)) open.push_back(t);
  if (open.empty()) return std::nullopt;
  const double reach = std::max(cam.surface_max, cam.floor_max);

  std::optional<View> best;
  const double x0 = costmap.origin_x, y0 = costmap.origin_y;
  const double w = costmap.width * costmap.resolution, h = costmap.height * costmap.resolution;
  for (double y = y0 + p.spacing / 2; y < y0 + h; y += p.spacing)
    for (double x = x0 + p.spacing / 2; x < x0 + w; x += p.spacing) {
      const int ci = costmap.index(x, y), mi = map.index(x, y);
      if (ci < 0 || mi < 0 || !map.free(mi)) continue;
      const int8_t cost = costmap.data[ci];
      if (cost < 0 || cost > p.max_cost) continue;
      const Point here{x, y};
      if (std::any_of(blacklist.begin(), blacklist.end(),
                      [&](const Point &b) { return distance(b, here) < p.blacklist_radius; }))
        continue;
      std::vector<Target> near;
      for (const auto &t : open)
        if (distance(here, t.p) <= reach) near.push_back(t);
      if (near.empty()) continue;
      const double travel = distance(here, {robot.x, robot.y});
      for (int k = 0; k < p.headings; ++k) {
        const Robot view{x, y, -kPi + 2 * kPi * k / p.headings};
        const double g = coverage.gain(map, near, view, cam, p.floor_weight);
        if (g < p.min_gain) continue;
        const double score = g / (1.0 + p.distance_weight * travel);
        if (!best || score > best->score) best = View{view, g, score};
      }
    }
  return best;
}

}  // namespace agv_map3d
