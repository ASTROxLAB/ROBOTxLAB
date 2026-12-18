// Forward kinematics (the pseudo-inverse of the inverse kinematics), and geometry changes
// through setParams.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::ChassisTwist;
  using swerve_lqr::Kinematics;
  using swerve_lqr::ModuleMount;
  using swerve_lqr::SwerveParams;
  using swerve_lqr::test::ModuleSet;
  using swerve_lqr::test::expectTwist;
  using swerve_lqr::test::kDt;
  using swerve_lqr::test::randomTwist;
  using swerve_lqr::test::rawParams;

  TEST(Kinematics, ForwardInvertsInverse)
  {
    const Kinematics swerve(rawParams());
    std::mt19937 prng(7);
    for (int trial = 0; trial < 200; ++trial)
    {
      const ChassisTwist twist = randomTwist(prng);
      expectTwist(swerve.forwardKin(swerve.inverseKin(twist, ModuleSet{}, kDt)), twist, 1e-12);
    }
  }

  TEST(Kinematics, PinvHandlesAsymmetry)
  {
    const std::array<ModuleMount, 4> locations = {{{"fl", 0.42, 0.31}, {"fr", 0.35, -0.27},
                                                   {"bl", -0.25, 0.33}, {"br", -0.38, -0.22}}};
    const Kinematics swerve(locations, rawParams());
    std::mt19937 prng(11);
    for (int trial = 0; trial < 200; ++trial)
    {
      const ChassisTwist twist = randomTwist(prng);
      expectTwist(swerve.forwardKin(swerve.inverseKin(twist, ModuleSet{}, kDt)), twist, 1e-12);
    }
  }

  TEST(Kinematics, SetParamsRebuilds)
  {
    Kinematics swerve(rawParams());
    SwerveParams params = rawParams();
    params.wheelbase = 1.0;
    params.trackwidth = 0.4;
    swerve.setParams(params);
    EXPECT_DOUBLE_EQ(swerve.moduleMounts()[0].lx, 0.5);
    EXPECT_DOUBLE_EQ(swerve.moduleMounts()[0].ly, 0.2);
    const ModuleSet modules = swerve.inverseKin(ChassisTwist{0.0, 0.0, 1.5}, ModuleSet{}, kDt);
    for (const auto &wheel : modules)
    {
      EXPECT_NEAR(wheel.speed, 1.5 * std::hypot(0.5, 0.2), 1e-12);
    }
    expectTwist(swerve.forwardKin(modules), ChassisTwist{0.0, 0.0, 1.5}, 1e-12);
  }

} // namespace
