// Friction-circle velocity profile, for every preset track and for special paths.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <string>

#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/track_preset.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::Projection;
  using swerve_lqr::SpeedParams;
  using swerve_lqr::TrajPoint;
  using swerve_lqr::Trajectory;
  using swerve_lqr::presetTrack;
  using swerve_lqr::projectOnto;
  using swerve_lqr::sampleByS;
  using swerve_lqr::trajFromPath;
  using swerve_lqr::test::pointsOf;
  using swerve_lqr::test::presetTraj;

  struct PresetGolden
  {
    std::string name;
    std::size_t samples;
    double total_s; // from the LQRxSWERVE.html reference run
  };

  class TrackProfile : public ::testing::TestWithParam<PresetGolden>
  {
  };

  TEST_P(TrackProfile, MatchesBrowserGeometry)
  {
    const Trajectory traj = presetTraj(GetParam().name, false);
    EXPECT_EQ(traj.points.size(), GetParam().samples);
    EXPECT_NEAR(traj.total_s, GetParam().total_s, 1e-9);
  }

  TEST_P(TrackProfile, RespectsSpeedLimits)
  {
    const SpeedParams profiler;
    const Trajectory traj = presetTraj(GetParam().name, false);
    for (const auto &point : traj.points)
    {
      EXPECT_LE(point.v_ref, profiler.v_max + 1e-12);
      EXPECT_GE(point.v_ref, 0.0);
      EXPECT_LE(std::abs(point.kappa) * point.v_ref * point.v_ref, profiler.a_lat * (1.0 + 1e-9));
      EXPECT_LE(point.a_ref, profiler.a_acc + 1e-12);
      EXPECT_GE(point.a_ref, -profiler.a_dec - 1e-12);
    }
  }

  TEST_P(TrackProfile, StartsAndEndsAtRest)
  {
    const Trajectory traj = presetTraj(GetParam().name, false);
    EXPECT_DOUBLE_EQ(traj.points.front().v_ref, 0.0);
    EXPECT_DOUBLE_EQ(traj.points.back().v_ref, 0.0);
    EXPECT_DOUBLE_EQ(traj.points.back().a_ref, 0.0);
  }

  TEST_P(TrackProfile, TrapezoidIsFeasible)
  {
    const SpeedParams profiler;
    const Trajectory traj = presetTraj(GetParam().name, false, "trap");
    for (std::size_t i = 0; i + 1 < traj.points.size(); ++i)
    {
      const auto &prev = traj.points[i];
      const auto &curr = traj.points[i + 1];
      const double implied =
          (curr.v_ref * curr.v_ref - prev.v_ref * prev.v_ref) / (2.0 * (curr.s - prev.s));
      EXPECT_LE(implied, profiler.a_acc + 1e-9) << "segment " << i;
      EXPECT_GE(implied, -profiler.a_dec - 1e-9) << "segment " << i;
    }
  }

  TEST_P(TrackProfile, SCurveUnderTrapezoid)
  {
    const Trajectory scurve = presetTraj(GetParam().name, false, "scurve");
    const Trajectory trap = presetTraj(GetParam().name, false, "trap");
    ASSERT_EQ(scurve.points.size(), trap.points.size());
    for (std::size_t i = 0; i < scurve.points.size(); ++i)
    {
      EXPECT_LE(scurve.points[i].v_ref, trap.points[i].v_ref + 1e-12) << "sample " << i;
    }
  }

  TEST_P(TrackProfile, DensePathReproduces)
  {
    // swerve_sim_node publishes the dense profiled samples; the controller re-profiles them.
    const auto preset = presetTrack(GetParam().name);
    const Trajectory original = presetTraj(GetParam().name, false);
    const Trajectory rebuilt =
        trajFromPath(pointsOf(original), SpeedParams{}, preset.is_closed);
    ASSERT_EQ(rebuilt.points.size(), original.points.size());
    EXPECT_NEAR(rebuilt.total_s, original.total_s, 1e-12);
    for (std::size_t i = 0; i < original.points.size(); ++i)
    {
      EXPECT_NEAR(rebuilt.points[i].kappa, original.points[i].kappa, 1e-12) << "sample " << i;
      EXPECT_NEAR(rebuilt.points[i].v_ref, original.points[i].v_ref, 1e-12) << "sample " << i;
    }
  }

  INSTANTIATE_TEST_SUITE_P(
      AllPresets, TrackProfile,
      ::testing::Values(
          PresetGolden{"scurve", 151, 17.950509997908444},
          PresetGolden{"corner90", 151, 13.606330721587135},
          PresetGolden{"slalom", 151, 23.398345146502766},
          PresetGolden{"sprint", 91, 13.599999999999991},
          PresetGolden{"circuit", 241, 32.690075432711531},
          PresetGolden{"figure8", 301, 35.947491634390609}),
      [](const ::testing::TestParamInfo<PresetGolden> &param_info)
      { return param_info.param.name; });

  TEST(VelProfile, PeriodicIsSeamless)
  {
    const Trajectory traj = presetTraj("circuit", true);
    ASSERT_TRUE(traj.is_closed);
    EXPECT_GT(traj.points.front().v_ref, 0.0);
    EXPECT_DOUBLE_EQ(traj.points.front().v_ref, traj.points.back().v_ref);
    EXPECT_DOUBLE_EQ(traj.points.front().a_ref, traj.points.back().a_ref);
    for (const auto &point : traj.points)
    {
      EXPECT_GT(point.v_ref, 0.0);
    }
  }

  TEST(VelProfile, SparsePathIsSplined)
  {
    const auto waypoints = presetTrack("sprint").waypoints; // 4 points, ~4.5 m apart
    const Trajectory traj = trajFromPath(waypoints, SpeedParams{}, false);
    EXPECT_EQ(traj.points.size(), 91u);
    EXPECT_NEAR(traj.total_s, 13.6, 1e-9);
  }

  TEST(VelProfile, DegenerateGivesEmpty)
  {
    EXPECT_TRUE(trajFromPath({}, SpeedParams{}, false).points.empty());
    EXPECT_TRUE(trajFromPath({{1.0, 2.0}}, SpeedParams{}, false).points.empty());
    const Trajectory empty;
    const TrajPoint point = sampleByS(empty, 1.0);
    EXPECT_DOUBLE_EQ(point.x, 0.0);
    EXPECT_DOUBLE_EQ(point.s, 0.0);
    const Projection proj = projectOnto(1.0, 1.0, empty, 0.0);
    EXPECT_DOUBLE_EQ(proj.ey, 0.0);
  }

} // namespace
