// LqrTracker: parity with the browser simulator, the effect of each controller feature, and
// the API.

#include <gtest/gtest.h>

#include <cmath>

#include "swerve_lqr_controller/dare_solver.hpp"
#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"

#include "closed_loop.hpp"
#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::DareResult;
  using swerve_lqr::LqrOutput;
  using swerve_lqr::LqrParams;
  using swerve_lqr::LqrTracker;
  using swerve_lqr::RobotState2D;
  using swerve_lqr::TrajPoint;
  using swerve_lqr::Trajectory;
  using swerve_lqr::projectOnto;
  using swerve_lqr::sampleByS;
  using swerve_lqr::solveDare;
  using swerve_lqr::test::LoopConfig;
  using swerve_lqr::test::LoopMetrics;
  using swerve_lqr::test::ModuleSet;
  using swerve_lqr::test::presetTraj;
  using swerve_lqr::test::simulateRun;

  bool isZeroCmd(const LqrOutput &output)
  {
    return output.cmd_body.vx == 0.0 && output.cmd_body.vy == 0.0 && output.cmd_body.omega == 0.0;
  }

  // Golden run: the LQRxSWERVE.html simulator core executed headless (Node.js) on the scurve
  // track with default parameters. The C++ controller declares the goal one control period later
  // than the browser (it only sees the post-step state on its next tick): 11.04 s + 0.02 s.
  TEST(LqrTracker, ReproducesBrowserRun)
  {
    const LoopMetrics metrics = simulateRun(LoopConfig{});
    ASSERT_TRUE(metrics.finished);
    EXPECT_EQ(metrics.samples, 553u);
    EXPECT_NEAR(metrics.t_finish_s, 11.06, 1e-9);
    EXPECT_NEAR(metrics.rmse_ey, 0.034577082443862636, 1e-6);
    EXPECT_NEAR(metrics.peak_ey, 0.11816846562806832, 1e-6);
    EXPECT_NEAR(metrics.stop_err_mm, 9.4198448304894118, 1e-3);
    EXPECT_DOUBLE_EQ(metrics.overshoot, 0.0);
  }

  TEST(LqrTracker, FeedforwardCutsError)
  {
    LoopConfig without_ff;
    without_ff.tweak = [](LqrParams &params)
    { params.feedforward = false; };
    const LoopMetrics with = simulateRun(LoopConfig{});
    const LoopMetrics without = simulateRun(without_ff);
    ASSERT_TRUE(with.finished);
    ASSERT_TRUE(without.finished);
    EXPECT_GT(without.rmse_ey, 3.0 * with.rmse_ey); // browser: 0.175 m vs 0.035 m
  }

  TEST(LqrTracker, EnvelopeStopsShort)
  {
    LoopConfig config_off;
    config_off.tweak = [](LqrParams &params)
    { params.no_overshoot = false; };
    const LoopMetrics m_off = simulateRun(config_off);
    const LoopMetrics m_on = simulateRun(LoopConfig{});
    ASSERT_TRUE(m_off.finished);
    ASSERT_TRUE(m_on.finished);
    EXPECT_GT(m_off.overshoot, 0.1); // browser: 0.30 m
    EXPECT_LT(m_on.overshoot, 0.005);
  }

  TEST(LqrTracker, RecoversFromDisturbance)
  {
    LoopConfig config;
    config.kick_time_s = 4.0; // +0.45 m sideways, +0.9 m/s, +25 deg, +1.2 rad/s mid-run
    const LoopMetrics metrics = simulateRun(config);
    ASSERT_TRUE(metrics.finished);
    EXPECT_GT(metrics.peak_ey, 0.4); // the kick really happened
    EXPECT_LT(metrics.stop_err_mm, 40.0);
    EXPECT_LT(metrics.overshoot, 0.005);
  }

  TEST(LqrTracker, ZeroWithoutTrajectory)
  {
    LqrTracker controller;
    EXPECT_FALSE(controller.trajLoaded());
    const LqrOutput output =
        controller.computeCmd(RobotState2D{1.0, 2.0, 0.3, 0.5, 0.0, 0.1}, ModuleSet{});
    EXPECT_TRUE(isZeroCmd(output));
    EXPECT_FALSE(output.finished);
    EXPECT_TRUE(controller.predictPath(RobotState2D{}).empty());
  }

  TEST(LqrTracker, HoldsStillAfterFinish)
  {
    LqrTracker controller;
    const Trajectory traj = presetTraj("sprint");
    controller.loadTraj(traj);
    const TrajPoint &goal = traj.points.back();

    LqrOutput output =
        controller.computeCmd(RobotState2D{goal.x - 0.01, goal.y, 0.0, 0.0, 0.0, 0.0}, ModuleSet{});
    EXPECT_TRUE(output.finished);
    EXPECT_TRUE(isZeroCmd(output));

    const RobotState2D displaced{goal.x - 1.0, goal.y + 0.5, 0.0, 0.0, 0.0, 0.0};
    output = controller.computeCmd(displaced, ModuleSet{});
    EXPECT_TRUE(output.finished);
    EXPECT_TRUE(isZeroCmd(output));
    EXPECT_TRUE(controller.predictPath(displaced).empty());

    controller.loadTraj(traj);
    output = controller.computeCmd(displaced, ModuleSet{});
    EXPECT_FALSE(output.finished);
    EXPECT_FALSE(isZeroCmd(output));
    EXPECT_LT(output.cmd_body.vy, 0.0); // 0.5 m left of the path: pulled back to the right
  }

  TEST(LqrTracker, PredictionFollowsPath)
  {
    LqrTracker controller;
    const Trajectory traj = presetTraj("scurve");
    controller.loadTraj(traj);
    controller.resetState(4.0);
    const TrajPoint start = sampleByS(traj, 4.0);
    const RobotState2D state{start.x, start.y, start.yaw, start.v_ref * std::cos(start.yaw),
                             start.v_ref * std::sin(start.yaw), 0.0};

    const auto pred = controller.predictPath(state, 1.6);
    ASSERT_EQ(pred.size(), 41u); // start + every 2nd of 80 steps
    EXPECT_DOUBLE_EQ(pred.front().x, state.x);
    EXPECT_DOUBLE_EQ(pred.front().y, state.y);
    double hint = 4.0;
    for (const auto &waypoint : pred)
    {
      const auto proj = projectOnto(waypoint.x, waypoint.y, traj, hint);
      hint = proj.point.s;
      EXPECT_LT(std::abs(proj.ey), 0.15);
    }
    EXPECT_GT(hint, 4.0 + 0.5 * start.v_ref * 1.6);
  }

  TEST(LqrTracker, SetParamsResolvesDare)
  {
    LqrTracker controller;
    EXPECT_NEAR(controller.dareGainXY().kp, 4.095356475973872, 1e-9);
    EXPECT_NEAR(controller.dareGainYaw().kp, 3.3588109792775978, 1e-9);

    LqrParams params;
    params.q_pos = 100.0;
    params.q_yaw = 50.0;
    controller.setParams(params);
    const DareResult dare_xy = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    const DareResult dare_yaw = solveDare(params.dt, params.q_yaw, params.q_omega, params.r_acc);
    EXPECT_DOUBLE_EQ(controller.dareGainXY().kp, dare_xy.kp);
    EXPECT_DOUBLE_EQ(controller.dareGainXY().kv, dare_xy.kv);
    EXPECT_DOUBLE_EQ(controller.dareGainYaw().kp, dare_yaw.kp);
    EXPECT_DOUBLE_EQ(controller.dareGainYaw().kv, dare_yaw.kv);
  }

} // namespace
