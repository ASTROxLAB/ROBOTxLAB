// SE(2) log and exp maps, and angle wrapping.

#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::ChassisPose;
  using swerve_lqr::ChassisTwist;
  using swerve_lqr::Kinematics;
  using swerve_lqr::wrapAngle;
  using swerve_lqr::test::kPi;
  using swerve_lqr::test::randomTwist;

  TEST(Se2LieOps, LogInvertsExp)
  {
    std::mt19937 prng(5);
    for (const double dt : {0.02, 0.1, 0.5})
    {
      for (int trial = 0; trial < 100; ++trial)
      {
        const ChassisTwist twist = randomTwist(prng);
        const ChassisTwist disc = logMapSE2(twist, dt);
        double dx_w = 0.0;
        double dy_w = 0.0;
        const ChassisPose end_pose = expMapSE2(ChassisPose{}, disc, dt, dx_w, dy_w);
        // Following the discretized twist for dt lands exactly on (vx*dt, vy*dt, omega*dt).
        EXPECT_NEAR(end_pose.x, twist.vx * dt, 1e-12);
        EXPECT_NEAR(end_pose.y, twist.vy * dt, 1e-12);
        EXPECT_NEAR(wrapAngle(end_pose.theta - twist.omega * dt), 0.0, 1e-12);
      }
    }
  }

  TEST(Se2LieOps, ExpMatchesIntegration)
  {
    const ChassisPose start{1.0, -2.0, 0.7};
    const ChassisTwist body{1.3, -0.4, 2.1};
    const double dt = 0.5;
    double dx_w = 0.0;
    double dy_w = 0.0;
    const ChassisPose exact = expMapSE2(start, body, dt, dx_w, dy_w);

    // Midpoint-rule integration of the rigid-body ODE with a constant body twist. The heading is
    // evaluated in closed form at each sub-step so 2e5 additions do not accumulate rounding.
    const int steps = 200000;
    const double sub_dt = dt / steps;
    double x = start.x;
    double y = start.y;
    for (int i = 0; i < steps; ++i)
    {
      const double th_mid = start.theta + body.omega * (static_cast<double>(i) + 0.5) * sub_dt;
      x += (body.vx * std::cos(th_mid) - body.vy * std::sin(th_mid)) * sub_dt;
      y += (body.vx * std::sin(th_mid) + body.vy * std::cos(th_mid)) * sub_dt;
    }
    const double theta_end = start.theta + body.omega * dt;
    EXPECT_NEAR(exact.x, x, 1e-9);
    EXPECT_NEAR(exact.y, y, 1e-9);
    EXPECT_NEAR(wrapAngle(exact.theta - theta_end), 0.0, 1e-12);
    EXPECT_NEAR(dx_w, exact.x - start.x, 1e-15);
    EXPECT_NEAR(dy_w, exact.y - start.y, 1e-15);
  }

  TEST(Se2LieOps, ExpSmallAngleContinuous)
  {
    const double dt = 0.02;
    const double omega_switch = 1e-5 / dt; // |omega*dt| = 1e-5 switches branches
    double dx_below = 0.0;
    double dy_below = 0.0;
    double dx_above = 0.0;
    double dy_above = 0.0;
    // Straddle the switch closely enough that the true displacement change is ~1e-16 m, so any
    // mismatch between the Taylor branch and the closed-form branch would show up here.
    const ChassisPose below = expMapSE2(
        ChassisPose{}, ChassisTwist{1.0, 0.5, (1.0 - 1e-9) * omega_switch}, dt, dx_below, dy_below);
    const ChassisPose above = expMapSE2(
        ChassisPose{}, ChassisTwist{1.0, 0.5, (1.0 + 1e-9) * omega_switch}, dt, dx_above, dy_above);
    EXPECT_NEAR(below.x, above.x, 1e-12);
    EXPECT_NEAR(below.y, above.y, 1e-12);
    EXPECT_NEAR(below.theta, above.theta, 1e-12);
  }

  TEST(Se2LieOps, WrapAngleIntoPiRange)
  {
    EXPECT_NEAR(wrapAngle(1.5 * kPi), -0.5 * kPi, 1e-12);
    EXPECT_NEAR(wrapAngle(-1.5 * kPi), 0.5 * kPi, 1e-12);
    EXPECT_NEAR(wrapAngle(7.0), 7.0 - 2.0 * kPi, 1e-12);
    EXPECT_NEAR(wrapAngle(0.5), 0.5, 1e-15);
  }

} // namespace
