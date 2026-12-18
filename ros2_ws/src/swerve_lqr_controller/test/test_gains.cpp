// DARE gains: parity with the browser simulator, weighting trends and degenerate inputs.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "swerve_lqr_controller/dare_solver.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::DareResult;
  using swerve_lqr::solveDare;
  using swerve_lqr::test::DareCase;

  // Reference values from LQRxSWERVE.html (its JavaScript SDA solver, run headless). They agree
  // with an independent NumPy Riccati value iteration (471 steps) to about 1e-13.
  TEST(DareSolver, MatchesBrowserGains)
  {
    const DareResult dare_xy = solveDare(0.02, 18.0, 4.0, 1.0);
    EXPECT_NEAR(dare_xy.kp, 4.095356475973872, 1e-9);
    EXPECT_NEAR(dare_xy.kv, 3.4522183833672986, 1e-9);
    EXPECT_NEAR(dare_xy.zeta, 0.8577011110019405, 1e-9);
    EXPECT_NEAR(dare_xy.P(0, 0), 758.66327223, 1e-6);
    EXPECT_NEAR(dare_xy.P(0, 1), 212.17445652, 1e-6);
    EXPECT_NEAR(dare_xy.P(1, 1), 178.73266373, 1e-6);

    const DareResult dare_yaw = solveDare(0.02, 12.0, 2.6, 1.0);
    EXPECT_NEAR(dare_yaw.kp, 3.3588109792775978, 1e-9);
    EXPECT_NEAR(dare_yaw.kv, 3.0268747993103853, 1e-9);
    EXPECT_NEAR(dare_yaw.zeta, 0.8292176075424929, 1e-9);
  }

  TEST(DareSolver, VelocityHeavyOverdamped)
  {
    const DareResult dare = solveDare(0.02, 1.0, 10.0, 5.0);
    EXPECT_GT(dare.zeta, 1.0);
    EXPECT_NEAR(dare.zeta, 1.2720035367872728, 1e-9);
  }

  TEST(DareSolver, PositionWeightStiffens)
  {
    double prev_kp = 0.0;
    for (const double q_pos : {1.0, 10.0, 100.0, 1000.0})
    {
      const DareResult dare = solveDare(0.02, q_pos, 4.0, 1.0);
      EXPECT_GT(dare.kp, prev_kp) << "q_pos=" << q_pos;
      prev_kp = dare.kp;
    }
  }

  TEST(DareSolver, DegenerateInputsFinite)
  {
    const std::vector<DareCase> cases = {
        {"ZeroDt", 0.0, 18.0, 4.0, 1.0},
        {"ZeroEffortWeight", 0.02, 18.0, 4.0, 0.0},
        {"NegativeStateWeights", 0.02, -1.0, -1.0, 1.0},
    };
    for (const auto &params : cases)
    {
      const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
      EXPECT_TRUE(std::isfinite(dare.kp)) << params.name;
      EXPECT_TRUE(std::isfinite(dare.kv)) << params.name;
      EXPECT_TRUE(std::isfinite(dare.zeta)) << params.name;
      EXPECT_GE(dare.kp, 0.0) << params.name;
      EXPECT_GE(dare.kv, 0.0) << params.name;
    }
  }

} // namespace
