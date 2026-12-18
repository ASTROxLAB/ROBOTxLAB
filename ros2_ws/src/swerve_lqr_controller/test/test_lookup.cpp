// Sampling by arc length, and projection onto the trajectory.

#include <gtest/gtest.h>

#include <cmath>

#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::Projection;
  using swerve_lqr::TrajPoint;
  using swerve_lqr::Trajectory;
  using swerve_lqr::projectOnto;
  using swerve_lqr::sampleByS;
  using swerve_lqr::test::presetTraj;

  TEST(TrajLookup, SampleClampsOpenPath)
  {
    const Trajectory traj = presetTraj("sprint", false);
    const TrajPoint middle = sampleByS(traj, 1.234);
    EXPECT_NEAR(middle.x, -6.8 + 1.234, 1e-12);
    EXPECT_NEAR(middle.y, 0.0, 1e-12);
    EXPECT_NEAR(middle.s, 1.234, 1e-12);
    EXPECT_DOUBLE_EQ(sampleByS(traj, -1.0).x, traj.points.front().x);
    EXPECT_DOUBLE_EQ(sampleByS(traj, 1e3).x, traj.points.back().x);
  }

  TEST(TrajLookup, SampleWrapsPeriodic)
  {
    const Trajectory traj = presetTraj("circuit", true);
    const TrajPoint near_start = sampleByS(traj, 1.0, true);
    const TrajPoint past_end = sampleByS(traj, traj.total_s + 1.0, true);
    const TrajPoint before_start = sampleByS(traj, -1.0, true);
    const TrajPoint near_end = sampleByS(traj, traj.total_s - 1.0, true);
    EXPECT_NEAR(near_start.x, past_end.x, 1e-9);
    EXPECT_NEAR(near_start.y, past_end.y, 1e-9);
    EXPECT_NEAR(before_start.x, near_end.x, 1e-9);
    EXPECT_NEAR(before_start.y, near_end.y, 1e-9);
  }

  TEST(TrajLookup, RecoversLateralOffset)
  {
    const Trajectory traj = presetTraj("sprint", false);
    const Projection left = projectOnto(1.0, 0.3, traj, 7.8);
    EXPECT_NEAR(left.ey, 0.3, 1e-12); // REP-103: +y (left of travel) is positive
    EXPECT_NEAR(left.point.s, 7.8, 1e-12);
    const Projection right = projectOnto(1.0, -0.3, traj, 7.8);
    EXPECT_NEAR(right.ey, -0.3, 1e-12);
  }

  TEST(TrajLookup, RecoversOffsetOnCurve)
  {
    const Trajectory traj = presetTraj("scurve", false);
    for (const double s : {3.0, 6.0, 9.0, 12.0})
    {
      const TrajPoint point = sampleByS(traj, s);
      const double nx = -std::sin(point.yaw);
      const double ny = std::cos(point.yaw);
      const Projection proj = projectOnto(point.x + 0.2 * nx, point.y + 0.2 * ny, traj, s);
      EXPECT_NEAR(proj.ey, 0.2, 5e-3) << "s=" << s;
      EXPECT_NEAR(proj.point.s, s, 2e-2) << "s=" << s;
    }
  }

  TEST(TrajLookup, FallsBackToGlobal)
  {
    const Trajectory traj = presetTraj("sprint", false);
    // Hint says s = 1.0 but the robot is at s = 9.8: outside the local window entirely.
    const Projection proj = projectOnto(3.0, 0.1, traj, 1.0);
    EXPECT_NEAR(proj.point.s, 9.8, 1e-12);
    EXPECT_NEAR(proj.ey, 0.1, 1e-12);
  }

  TEST(TrajLookup, FollowsFigure8Branch)
  {
    const Trajectory traj = presetTraj("figure8", true);
    // The figure-8 crosses itself at the origin: at the start and again at waypoint 5.
    const double s_cross = traj.points[5 * 30].s;
    ASSERT_GT(s_cross, 1.0);
    const Projection second = projectOnto(0.0, 0.0, traj, s_cross - 0.3);
    EXPECT_NEAR(second.point.s, s_cross, 1e-9);
    const Projection first = projectOnto(0.0, 0.0, traj, 0.3);
    EXPECT_NEAR(first.point.s, 0.0, 1e-9);
  }

} // namespace
