// Inverse kinematics and its post-processing stages: azimuth optimization, cosine scaling
// and desaturation.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::ChassisTwist;
  using swerve_lqr::Kinematics;
  using swerve_lqr::SwerveParams;
  using swerve_lqr::wrapAngle;
  using swerve_lqr::test::ModuleSet;
  using swerve_lqr::test::expectTwist;
  using swerve_lqr::test::kDt;
  using swerve_lqr::test::kPi;
  using swerve_lqr::test::randomAngles;
  using swerve_lqr::test::randomTwist;
  using swerve_lqr::test::rawParams;

  TEST(Kinematics, LayoutFollowsRep103)
  {
    SwerveParams params;
    params.wheelbase = 0.8;
    params.trackwidth = 0.5;
    const Kinematics swerve(params);
    const auto &mounts = swerve.moduleMounts();
    EXPECT_EQ(mounts[0].name, "fl");
    EXPECT_EQ(mounts[1].name, "fr");
    EXPECT_EQ(mounts[2].name, "bl");
    EXPECT_EQ(mounts[3].name, "br");
    EXPECT_DOUBLE_EQ(mounts[0].lx, 0.4);
    EXPECT_DOUBLE_EQ(mounts[0].ly, 0.25);
    EXPECT_DOUBLE_EQ(mounts[1].lx, 0.4);
    EXPECT_DOUBLE_EQ(mounts[1].ly, -0.25);
    EXPECT_DOUBLE_EQ(mounts[2].lx, -0.4);
    EXPECT_DOUBLE_EQ(mounts[2].ly, 0.25);
    EXPECT_DOUBLE_EQ(mounts[3].lx, -0.4);
    EXPECT_DOUBLE_EQ(mounts[3].ly, -0.25);
  }

  TEST(Kinematics, TranslationAligns)
  {
    const Kinematics swerve(rawParams());
    const ModuleSet modules = swerve.inverseKin(ChassisTwist{1.0, 1.0, 0.0}, ModuleSet{}, kDt);
    for (const auto &wheel : modules)
    {
      EXPECT_NEAR(wheel.angle, 0.25 * kPi, 1e-12);
      EXPECT_NEAR(wheel.speed, std::sqrt(2.0), 1e-12);
    }
  }

  TEST(Kinematics, RotationIsTangential)
  {
    const Kinematics swerve(rawParams());
    const double omega = 2.0;
    const ModuleSet modules = swerve.inverseKin(ChassisTwist{0.0, 0.0, omega}, ModuleSet{}, kDt);
    const auto &mounts = swerve.moduleMounts();
    for (std::size_t i = 0; i < 4; ++i)
    {
      const double radius = std::hypot(mounts[i].lx, mounts[i].ly);
      const double vx = modules[i].speed * std::cos(modules[i].angle);
      const double vy = modules[i].speed * std::sin(modules[i].angle);
      EXPECT_NEAR(modules[i].speed, omega * radius, 1e-12);
      EXPECT_NEAR(vx * mounts[i].lx + vy * mounts[i].ly, 0.0, 1e-12); // perpendicular to radius
      EXPECT_GT(mounts[i].lx * vy - mounts[i].ly * vx, 0.0);          // counter-clockwise
    }
  }

  TEST(Kinematics, AzimuthOptMax90Deg)
  {
    SwerveParams params = rawParams();
    params.azimuth_opt = true;
    const Kinematics swerve(params);
    std::mt19937 prng(3);
    for (int trial = 0; trial < 500; ++trial)
    {
      const ChassisTwist twist = randomTwist(prng);
      const ModuleSet current = randomAngles(prng);
      const ModuleSet target = swerve.inverseKin(twist, current, kDt);
      for (std::size_t i = 0; i < 4; ++i)
      {
        EXPECT_LE(std::abs(wrapAngle(target[i].angle - current[i].angle)), 0.5 * kPi + 1e-12);
      }
      // Flipping the pod and reversing the wheel leaves the wheel velocity vector unchanged.
      expectTwist(swerve.forwardKin(target), twist, 1e-12);
    }
  }

  TEST(Kinematics, AzimuthOptReversesDrive)
  {
    SwerveParams params = rawParams();
    params.azimuth_opt = true;
    const Kinematics swerve(params);
    const ModuleSet modules = swerve.inverseKin(ChassisTwist{-1.0, 0.0, 0.0}, ModuleSet{}, kDt);
    for (const auto &wheel : modules)
    {
      EXPECT_NEAR(std::abs(wrapAngle(wheel.angle)), 0.0, 1e-12);
      EXPECT_NEAR(wheel.speed, -1.0, 1e-12);
    }
  }

  TEST(Kinematics, CosineScaleAttenuates)
  {
    SwerveParams params = rawParams();
    params.cosine_scale = true;
    const Kinematics swerve(params);
    const double heading = kPi / 3.0; // 60 deg away from the pods, which point at 0
    const ChassisTwist twist{std::cos(heading), std::sin(heading), 0.0};
    const ModuleSet modules = swerve.inverseKin(twist, ModuleSet{}, kDt);
    for (const auto &wheel : modules)
    {
      EXPECT_NEAR(wheel.angle, heading, 1e-12);
      EXPECT_NEAR(wheel.speed, 0.5, 1e-12);
    }
    // Aligned pods are not attenuated.
    ModuleSet aligned{};
    for (auto &wheel : aligned)
    {
      wheel.angle = heading;
    }
    for (const auto &wheel : swerve.inverseKin(twist, aligned, kDt))
    {
      EXPECT_NEAR(wheel.speed, 1.0, 1e-12);
    }
  }

  TEST(Kinematics, DesaturateKeepsCenter)
  {
    SwerveParams params = rawParams();
    params.desaturate = true;
    params.wheel_v_max = 2.0;
    const Kinematics swerve(params);
    const ChassisTwist twist{3.0, 1.0, 3.0};
    const ModuleSet modules = swerve.inverseKin(twist, ModuleSet{}, kDt);

    double max_speed = 0.0;
    for (const auto &wheel : modules)
    {
      max_speed = std::max(max_speed, std::abs(wheel.speed));
    }
    EXPECT_NEAR(max_speed, 2.0, 1e-12);

    // All modules scaled by one factor: the realised twist is a pure rescaling of the
    // discretized command, so the instantaneous centre of rotation is unchanged.
    const ChassisTwist disc = logMapSE2(twist, kDt);
    const ChassisTwist realised = swerve.forwardKin(modules);
    const double scale = realised.omega / disc.omega;
    EXPECT_GT(scale, 0.0);
    EXPECT_LT(scale, 1.0);
    EXPECT_NEAR(realised.vx, scale * disc.vx, 1e-12);
    EXPECT_NEAR(realised.vy, scale * disc.vy, 1e-12);
  }

  TEST(Kinematics, NoDesaturateBelowLimit)
  {
    SwerveParams params = rawParams();
    params.desaturate = true;
    const Kinematics swerve(params);
    const ChassisTwist twist{0.8, -0.3, 0.5};
    const ChassisTwist disc = logMapSE2(twist, kDt);
    expectTwist(swerve.forwardKin(swerve.inverseKin(twist, ModuleSet{}, kDt)), disc, 1e-12);
  }

  TEST(Kinematics, ZeroTwistHoldsAzimuth)
  {
    const Kinematics swerve{SwerveParams{}};
    const ModuleSet current = {{{0.3, 0.0}, {-1.2, 0.0}, {2.0, 0.0}, {-2.9, 0.0}}};
    const ModuleSet modules = swerve.inverseKin(ChassisTwist{}, current, kDt);
    for (std::size_t i = 0; i < 4; ++i)
    {
      EXPECT_DOUBLE_EQ(modules[i].angle, current[i].angle);
      EXPECT_DOUBLE_EQ(modules[i].speed, 0.0);
    }
  }

} // namespace
