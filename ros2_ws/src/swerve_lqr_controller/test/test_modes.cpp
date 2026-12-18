// Single runs on every preset track in every heading mode, and the crab and spin modes.

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include "closed_loop.hpp"
#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::HeadingMode;
  using swerve_lqr::LqrParams;
  using swerve_lqr::wrapAngle;
  using swerve_lqr::test::LoopConfig;
  using swerve_lqr::test::LoopMetrics;
  using swerve_lqr::test::kPi;
  using swerve_lqr::test::simulateRun;

  const char *headingName(HeadingMode mode)
  {
    switch (mode)
    {
    case HeadingMode::Crab:
      return "crab";
    case HeadingMode::Spin:
      return "spin";
    default:
      return "tangent";
    }
  }

  struct PresetCase
  {
    std::string track;
    HeadingMode heading;
  };

  std::vector<PresetCase> presetCases()
  {
    std::vector<PresetCase> cases;
    for (const std::string track : {"scurve", "corner90", "slalom", "sprint", "circuit", "figure8"})
    {
      for (const HeadingMode mode : {HeadingMode::Tangent, HeadingMode::Crab, HeadingMode::Spin})
      {
        cases.push_back(PresetCase{track, mode});
      }
    }
    return cases;
  }

  class PresetRun : public ::testing::TestWithParam<PresetCase>
  {
  };

  TEST_P(PresetRun, StopsWithoutOvershoot)
  {
    LoopConfig config;
    config.track = GetParam().track;
    config.heading = GetParam().heading;
    const LoopMetrics metrics = simulateRun(config);

    ASSERT_TRUE(metrics.finished) << "goal not reached within " << config.max_time_s << " s";
    // Worst browser-simulator result over all 18 cases: final stop 12.0 mm, overshoot 0,
    // RMSE 0.0433 m, peak |ey| 0.176 m, heading RMS 0.030 rad. The bounds leave headroom.
    EXPECT_LT(metrics.stop_err_mm, 40.0); // goal_pos_tol
    EXPECT_LT(metrics.overshoot, 0.005);
    EXPECT_LT(metrics.rmse_ey, 0.06);
    EXPECT_LT(metrics.peak_ey, 0.25);
    EXPECT_LT(metrics.heading_rms, 0.05);
    EXPECT_LE(metrics.max_wheel_v, LqrParams{}.swerve.wheel_v_max + 1e-9);
  }

  INSTANTIATE_TEST_SUITE_P(
      AllPresets, PresetRun, ::testing::ValuesIn(presetCases()),
      [](const ::testing::TestParamInfo<PresetCase> &param_info)
      {
        return param_info.param.track + "_" + headingName(param_info.param.heading);
      });

  TEST(LqrModes, CrabKeepsHeading)
  {
    LoopConfig config;
    config.track = "slalom";
    config.heading = HeadingMode::Crab;
    const LoopMetrics metrics = simulateRun(config);
    ASSERT_TRUE(metrics.finished);
    EXPECT_LT(metrics.heading_peak, 0.01);
    EXPECT_LT(std::abs(metrics.final_pose.theta), 0.01);
  }

  TEST(LqrModes, SpinEndsHalfTurn)
  {
    LoopConfig config;
    config.track = "sprint";
    config.heading = HeadingMode::Spin;
    const LoopMetrics metrics = simulateRun(config);
    ASSERT_TRUE(metrics.finished);
    EXPECT_LT(std::abs(wrapAngle(metrics.final_pose.theta - kPi)), 0.05);
  }

} // namespace
