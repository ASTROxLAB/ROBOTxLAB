// Loop mode on closed and open tracks.

#include <gtest/gtest.h>

#include <string>

#include "closed_loop.hpp"

namespace
{

  using swerve_lqr::test::LoopConfig;
  using swerve_lqr::test::LoopMetrics;
  using swerve_lqr::test::simulateRun;

  TEST(LoopMode, LapsClosedTracks)
  {
    for (const std::string track : {"circuit", "figure8"})
    {
      LoopConfig config;
      config.track = track;
      config.loop_mode = true;
      config.max_time_s = 40.0;
      const LoopMetrics metrics = simulateRun(config);
      EXPECT_FALSE(metrics.finished) << track;
      EXPECT_GE(metrics.laps, 2) << track; // ~80 m driven on 32.7 m / 35.9 m tracks
      EXPECT_LT(metrics.rmse_ey, 0.05) << track;
      EXPECT_LT(metrics.peak_ey, 0.2) << track;
    }
  }

  // Golden run: browser simulator, slalom in loop mode for 30 s. The slalom ends mid-curve, so
  // this only matches if the controller restarts its jerk limiter when the robot is put back on
  // the start (without the restart: RMSE 0.0084 m, peak 0.0200 m).
  TEST(LoopMode, MatchesBrowserRestart)
  {
    LoopConfig config;
    config.track = "slalom";
    config.loop_mode = true;
    config.max_time_s = 30.0;
    const LoopMetrics metrics = simulateRun(config);
    EXPECT_EQ(metrics.laps, 2);
    EXPECT_NEAR(metrics.rmse_ey, 0.00631196787925430, 1e-6);
    EXPECT_NEAR(metrics.peak_ey, 0.0156037042278292, 1e-6);
    EXPECT_NEAR(metrics.final_pose.x, -3.939202, 1e-5);
    EXPECT_NEAR(metrics.final_pose.y, 2.060337, 1e-5);
  }

  TEST(LoopMode, OpenTrackRestartsClean)
  {
    for (const std::string track : {"scurve", "corner90", "slalom", "sprint"})
    {
      LoopConfig config;
      config.track = track;
      config.loop_mode = true;
      config.max_time_s = 30.0;
      const LoopMetrics metrics = simulateRun(config);
      EXPECT_FALSE(metrics.finished) << track;
      EXPECT_GE(metrics.laps, 2) << track;
      EXPECT_LT(metrics.rmse_ey, 0.06) << track;
      EXPECT_LT(metrics.peak_ey, 0.25) << track;
    }
  }

} // namespace
