// Module stepping (steering slew, drive acceleration, pose integration) and module sync.

#include <gtest/gtest.h>

#include <cmath>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::ChassisPose;
  using swerve_lqr::ChassisTwist;
  using swerve_lqr::Kinematics;
  using swerve_lqr::ModuleState;
  using swerve_lqr::StepResult;
  using swerve_lqr::SwerveParams;
  using swerve_lqr::test::ModuleSet;
  using swerve_lqr::test::expectTwist;
  using swerve_lqr::test::kDt;
  using swerve_lqr::test::rawParams;

  TEST(ModuleStep, StepRespectsLimits)
  {
    SwerveParams params;
    params.slew_rate = 14.0;
    params.accel_limit = 9.0;
    const Kinematics swerve(params);
    ModuleSet modules{};
    ModuleSet targets{};
    for (auto &target : targets)
    {
      target = ModuleState{2.0, 3.0};
    }
    swerve.stepModules(ChassisPose{}, 0.0, 0.0, modules, targets, kDt);
    for (const auto &wheel : modules)
    {
      EXPECT_NEAR(wheel.angle, 14.0 * kDt, 1e-12);
      EXPECT_NEAR(wheel.speed, 9.0 * kDt, 1e-12);
    }
  }

  TEST(ModuleStep, StepSettlesOnTwist)
  {
    const Kinematics swerve(rawParams());
    const ChassisTwist command{1.0, 0.5, 0.8};
    ModuleSet modules{};
    const ModuleSet targets = swerve.inverseKin(command, modules, kDt);

    ChassisPose pose{};
    double vx = 0.0;
    double vy = 0.0;
    StepResult last{};
    for (int i = 0; i < 100; ++i)
    {
      last = swerve.stepModules(pose, vx, vy, modules, targets, kDt);
      pose = last.pose;
      vx = last.vx_world;
      vy = last.vy_world;
    }
    expectTwist(last.body_twist, command, 1e-12);
    EXPECT_NEAR(last.omega, command.omega, 1e-12);
    // The reported world velocity is step-consistent (chord of the arc / dt), i.e. the body
    // speed times sin(dth/2) / (dth/2), and the longitudinal acceleration has vanished.
    const double half_dth = 0.5 * command.omega * kDt;
    const double chord_factor = std::sin(half_dth) / half_dth;
    EXPECT_NEAR(std::hypot(vx, vy), std::hypot(command.vx, command.vy) * chord_factor, 1e-12);
    EXPECT_NEAR(last.a_long, 0.0, 1e-9);
  }

  TEST(ModuleStep, SyncMatchesVelocity)
  {
    const Kinematics swerve(rawParams());
    const double theta = 0.9;
    const double vx_w = 1.2;
    const double vy_w = -0.7;
    const double omega = 0.6;
    ModuleSet modules{};
    swerve.syncModules(theta, vx_w, vy_w, omega, modules);
    const ChassisTwist body = swerve.forwardKin(modules);
    EXPECT_NEAR(body.vx * std::cos(theta) - body.vy * std::sin(theta), vx_w, 1e-12);
    EXPECT_NEAR(body.vx * std::sin(theta) + body.vy * std::cos(theta), vy_w, 1e-12);
    EXPECT_NEAR(body.omega, omega, 1e-12);
  }

} // namespace
