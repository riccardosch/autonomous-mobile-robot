#include <gtest/gtest.h>

#include <vector>

#include "agv_map3d/coverage.hpp"
#include "test_grid.hpp"

using namespace agv_map3d;

namespace {
constexpr double kRes = 0.1;   // 10 cm cells
const CameraModel kCam{};      // 57 deg, surfaces 0.5-3 m, floor 1.3-3.5 m

// The wall cell (x, y) of a grid, as a target.
Target wall(const Grid &g, double x, double y) { int i = g.index(x, y); return {i, Kind::Surface, g.point(i)}; }
Target floor_at(const Grid &g, double x, double y) { int i = g.index(x, y); return {i, Kind::Floor, g.point(i)}; }
}  // namespace

TEST(Coverage, TargetsAreSurfacesFacingFreeSpaceAndAFloorLattice) {
  const Grid g = grid({
    "#####",
    "#...#",
    "#####",
  }, kRes);
  const auto t = make_targets(g, 2);
  int surfaces = 0, floor = 0;
  for (const auto &x : t) (x.kind == Kind::Surface ? surfaces : floor)++;
  EXPECT_EQ(surfaces, 8);   // the 8 wall cells touching the 3 free ones (corners do not)
  EXPECT_EQ(floor, 0);      // stride 2: the free row is row 1, odd
  int floor1 = 0;
  for (const auto &x : make_targets(g, 1)) floor1 += x.kind == Kind::Floor;
  EXPECT_EQ(floor1, 3);     // stride 1: every free cell
}

TEST(Coverage, SeesAWallInFrontWithinRange) {
  const Grid g = room(60, 20, kRes);            // 6 x 2 m inside walls
  const Target w = wall(g, 5.95, 1.0);          // right wall
  EXPECT_TRUE(sees(g, Robot{3.5, 1.0, 0.0}, w, kCam));          // 2.45 m ahead
  EXPECT_FALSE(sees(g, Robot{3.5, 1.0, 3.14159}, w, kCam));     // looking away
  EXPECT_FALSE(sees(g, Robot{1.0, 1.0, 0.0}, w, kCam));         // 4.95 m: too far
  EXPECT_FALSE(sees(g, Robot{5.7, 1.0, 0.0}, w, kCam));         // 0.25 m: too close
}

TEST(Coverage, FloorOnlyFromItsOwnBand) {
  const Grid g = room(60, 20, kRes);
  EXPECT_FALSE(sees(g, Robot{1.0, 1.0, 0.0}, floor_at(g, 2.0, 1.0), kCam));   // 1 m: too grazing
  EXPECT_TRUE(sees(g, Robot{1.0, 1.0, 0.0}, floor_at(g, 3.0, 1.0), kCam));    // 2 m
}

TEST(Coverage, NothingThroughWalls) {
  const Grid g = grid({
    "##########",
    "#...#....#",
    "#...#....#",
    "##########",
  }, 0.5);
  const Robot view{1.0, 1.0, 0.0};
  EXPECT_TRUE(sees(g, view, wall(g, 2.25, 1.25), CameraModel{}));        // the middle wall itself
  EXPECT_FALSE(sees(g, view, wall(g, 4.75, 1.25), CameraModel{}));       // the far wall, behind it
  EXPECT_FALSE(sees(g, view, floor_at(g, 3.25, 1.25), CameraModel{}));   // floor behind it
}

TEST(Coverage, ObserveRemembersAndRatiosGrow) {
  const Grid g = room(60, 20, kRes);
  const auto targets = make_targets(g, 2);
  Coverage cov(kRes);
  EXPECT_DOUBLE_EQ(cov.ratio(targets, Kind::Surface), 0.0);
  const int first = cov.observe(g, targets, Robot{3.0, 1.0, 0.0}, kCam);
  EXPECT_GT(first, 0);
  EXPECT_EQ(cov.observe(g, targets, Robot{3.0, 1.0, 0.0}, kCam), 0);   // nothing new the second time
  EXPECT_GT(cov.ratio(targets, Kind::Surface), 0.0);
  EXPECT_LT(cov.ratio(targets, Kind::Surface), 1.0);
}

TEST(Coverage, NextViewLooksAtWhatIsNotSeenAndStopsWhenAllIsSeen) {
  const Grid g = room(60, 20, kRes);
  const auto targets = make_targets(g, 2);
  Coverage cov(kRes);
  ViewParams p;
  p.min_gain = 3;
  // Everything on the right half already seen: the next view must face left (-x).
  for (double x = 3.0; x <= 5.5; x += 0.5) cov.observe(g, targets, Robot{x, 1.0, 0.0}, kCam);
  for (double yaw : {1.5708, -1.5708}) cov.observe(g, targets, Robot{4.5, 1.0, yaw}, kCam);
  const auto v = next_view(g, g, Robot{4.0, 1.0, 0.0}, targets, cov, kCam, p, {});
  ASSERT_TRUE(v);
  EXPECT_LT(v->pose.x, 4.0);
  // Look around from everywhere: then nothing worth a trip is left.
  for (double x = 0.6; x < 5.5; x += 0.25)
    for (int k = 0; k < 16; ++k) cov.observe(g, targets, Robot{x, 1.0, -3.14159 + k * 3.14159 / 8}, kCam);
  EXPECT_FALSE(next_view(g, g, Robot{4.0, 1.0, 0.0}, targets, cov, kCam, p, {}));
}

TEST(Coverage, BlacklistedSpotsAreNotProposed) {
  const Grid g = room(30, 30, kRes);
  const auto targets = make_targets(g, 2);
  Coverage cov(kRes);
  ViewParams p;
  p.min_gain = 1;
  const auto v = next_view(g, g, Robot{1.5, 1.5, 0.0}, targets, cov, kCam, p, {});
  ASSERT_TRUE(v);
  const auto w = next_view(g, g, Robot{1.5, 1.5, 0.0}, targets, cov, kCam, p, {{v->pose.x, v->pose.y}});
  ASSERT_TRUE(w);
  EXPECT_GE(distance({v->pose.x, v->pose.y}, {w->pose.x, w->pose.y}), p.blacklist_radius);
}
