// Path geometry: waypoint deduplication, the centripetal Catmull-Rom spline, arc length and
// curvature.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "swerve_lqr_controller/path_spline.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/track_preset.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::SpeedParams;
  using swerve_lqr::Trajectory;
  using swerve_lqr::Waypoint2D;
  using swerve_lqr::catmullRom;
  using swerve_lqr::dedupPoints;
  using swerve_lqr::presetTrack;
  using swerve_lqr::trajFromPath;
  using swerve_lqr::test::circlePath;
  using swerve_lqr::test::presetTraj;

  TEST(PathSpline, DedupDropsNearPoints)
  {
    const std::vector<Waypoint2D> points = {{0.0, 0.0}, {0.01, 0.0}, {1.0, 0.0}, {1.0, 0.02},
                                            {2.0, 0.0}};
    const auto result = dedupPoints(points, 0.05);
    ASSERT_EQ(result.size(), 3u);
    EXPECT_DOUBLE_EQ(result[1].x, 1.0);
    EXPECT_DOUBLE_EQ(result[2].x, 2.0);
  }

  TEST(CatmullRom, OpenPassesWaypoints)
  {
    const auto waypoints = presetTrack("scurve").waypoints;
    const auto result = catmullRom(waypoints, 30, false);
    ASSERT_EQ(result.size(), (waypoints.size() - 1) * 30 + 1);
    for (std::size_t j = 0; j < waypoints.size(); ++j)
    {
      EXPECT_NEAR(result[j * 30].x, waypoints[j].x, 1e-12) << "waypoint " << j;
      EXPECT_NEAR(result[j * 30].y, waypoints[j].y, 1e-12) << "waypoint " << j;
    }
  }

  TEST(CatmullRom, ClosedReturnsToStart)
  {
    const auto waypoints = presetTrack("circuit").waypoints;
    const auto result = catmullRom(waypoints, 30, true);
    ASSERT_EQ(result.size(), waypoints.size() * 30 + 1);
    for (std::size_t j = 0; j < waypoints.size(); ++j)
    {
      EXPECT_NEAR(result[j * 30].x, waypoints[j].x, 1e-12) << "waypoint " << j;
      EXPECT_NEAR(result[j * 30].y, waypoints[j].y, 1e-12) << "waypoint " << j;
    }
    EXPECT_DOUBLE_EQ(result.back().x, result.front().x);
    EXPECT_DOUBLE_EQ(result.back().y, result.front().y);
  }

  TEST(ArcGeometry, ArcLengthIsCumulative)
  {
    const Trajectory traj = presetTraj("slalom", false);
    ASSERT_GE(traj.points.size(), 2u);
    EXPECT_DOUBLE_EQ(traj.points.front().s, 0.0);
    for (std::size_t i = 1; i < traj.points.size(); ++i)
    {
      const auto &prev = traj.points[i - 1];
      const auto &curr = traj.points[i];
      EXPECT_GT(curr.s, prev.s);
      EXPECT_NEAR(curr.s - prev.s, std::hypot(curr.x - prev.x, curr.y - prev.y), 1e-12);
    }
    EXPECT_DOUBLE_EQ(traj.total_s, traj.points.back().s);
  }

  TEST(ArcGeometry, SprintStraightAtVmax)
  {
    const Trajectory traj = presetTraj("sprint", false);
    double v_peak = 0.0;
    for (const auto &point : traj.points)
    {
      EXPECT_DOUBLE_EQ(point.kappa, 0.0);
      EXPECT_DOUBLE_EQ(point.yaw, 0.0);
      v_peak = std::max(v_peak, point.v_ref);
    }
    EXPECT_NEAR(v_peak, SpeedParams{}.v_max, 1e-12);
  }

  TEST(ArcGeometry, CircleKappaIsInvRadius)
  {
    SpeedParams profiler;
    profiler.stop_at_goal = false;
    for (const bool is_ccw : {true, false})
    {
      const Trajectory traj = trajFromPath(circlePath(2.0, 200, is_ccw), profiler, true);
      ASSERT_EQ(traj.points.size(), 201u);
      for (const auto &point : traj.points)
      {
        EXPECT_NEAR(point.kappa, (is_ccw ? 0.5 : -0.5), 1e-9);
      }
    }
  }

  TEST(ArcGeometry, CircleHoldsLateralLimit)
  {
    SpeedParams profiler;
    profiler.stop_at_goal = false;
    const Trajectory traj = trajFromPath(circlePath(2.0, 200, true), profiler, true);
    const double v_lat = std::sqrt(profiler.a_lat / (0.5 + 1e-5));
    for (const auto &point : traj.points)
    {
      EXPECT_NEAR(point.v_ref, v_lat, 1e-9);
      EXPECT_NEAR(point.a_ref, 0.0, 1e-6);
    }
  }

} // namespace
