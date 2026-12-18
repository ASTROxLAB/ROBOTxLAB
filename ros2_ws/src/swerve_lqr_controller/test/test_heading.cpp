// Heading reference: mode parsing, and the tangent, crab and spin modes.

#include <gtest/gtest.h>

#include <cmath>

#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/path_types.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::HeadingMode;
  using swerve_lqr::HeadingState;
  using swerve_lqr::TrajPoint;
  using swerve_lqr::headingRef;
  using swerve_lqr::parseHeading;
  using swerve_lqr::test::kPi;

  TEST(HeadingRef, ParseFallsBackTangent)
  {
    EXPECT_EQ(parseHeading("crab"), HeadingMode::Crab);
    EXPECT_EQ(parseHeading("spin"), HeadingMode::Spin);
    EXPECT_EQ(parseHeading("tangent"), HeadingMode::Tangent);
    EXPECT_EQ(parseHeading("sideways"), HeadingMode::Tangent);
  }

  TrajPoint headingProbe(double s)
  {
    TrajPoint probe;
    probe.yaw = 0.7;
    probe.kappa = 0.5;
    probe.dkappa_ds = 0.1;
    probe.s = s;
    probe.v_ref = 2.0;
    probe.a_ref = 0.5;
    return probe;
  }

  TEST(HeadingRef, CrabModeHoldsZeroHeading)
  {
    const HeadingState state = headingRef(headingProbe(3.0), 10.0, HeadingMode::Crab, 4.0, 8.0);
    EXPECT_DOUBLE_EQ(state.theta, 0.0);
    EXPECT_DOUBLE_EQ(state.omega_ref, 0.0);
    EXPECT_DOUBLE_EQ(state.alpha_ref, 0.0);
  }

  TEST(HeadingRef, TangentFollowsPathYaw)
  {
    const HeadingState state =
        headingRef(headingProbe(3.0), 10.0, HeadingMode::Tangent, 4.0, 8.0);
    EXPECT_DOUBLE_EQ(state.theta, 0.7);
    EXPECT_NEAR(state.omega_ref, 0.5 * 2.0, 1e-12);                   // kappa * v
    EXPECT_NEAR(state.alpha_ref, 0.5 * 0.5 + 0.1 * 2.0 * 2.0, 1e-12); // kappa * a + dkappa/ds * v^2

    TrajPoint sharp = headingProbe(3.0);
    sharp.kappa = 5.0;
    const HeadingState clamped = headingRef(sharp, 10.0, HeadingMode::Tangent, 4.0, 8.0);
    EXPECT_DOUBLE_EQ(clamped.omega_ref, 4.0);
  }

  TEST(HeadingRef, SpinTurnsHalfRev)
  {
    const double total_s = 10.0;
    const auto heading_at = [&](double s)
    {
      return headingRef(headingProbe(s), total_s, HeadingMode::Spin, 4.0, 8.0, false);
    };
    EXPECT_NEAR(heading_at(0.0).theta, 0.0, 1e-12);
    EXPECT_NEAR(heading_at(0.0).omega_ref, 0.0, 1e-12);
    EXPECT_NEAR(heading_at(0.5 * total_s).theta, 0.5 * kPi, 1e-12);
    EXPECT_NEAR(heading_at(0.5 * total_s).omega_ref, 6.0 * kPi * 0.25 / total_s * 2.0, 1e-12);
    EXPECT_NEAR(std::abs(heading_at(total_s).theta), kPi, 1e-12);
    EXPECT_NEAR(heading_at(total_s).omega_ref, 0.0, 1e-12);
  }

  TEST(HeadingRef, PeriodicSpinReturns)
  {
    const double total_s = 10.0;
    const auto heading_at = [&](double s)
    {
      return headingRef(headingProbe(s), total_s, HeadingMode::Spin, 4.0, 8.0, true);
    };
    EXPECT_NEAR(heading_at(0.0).theta, 0.0, 1e-12);
    EXPECT_NEAR(heading_at(0.25 * total_s).theta, 0.5 * kPi, 1e-12);
    EXPECT_NEAR(heading_at(0.25 * total_s).omega_ref, kPi * kPi / total_s * 2.0, 1e-12);
    EXPECT_NEAR(std::abs(heading_at(0.5 * total_s).theta), kPi, 1e-12);
    EXPECT_NEAR(heading_at(total_s).theta, 0.0, 1e-12);
  }

} // namespace
