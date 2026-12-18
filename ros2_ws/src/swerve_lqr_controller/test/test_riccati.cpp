// DARE solver properties on a grid of weightings: the Riccati equation, symmetry and
// positive definiteness, closed-loop stability, an independent value iteration and the
// damping ratio.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <cmath>
#include <complex>

#include "swerve_lqr_controller/dare_solver.hpp"

#include "test_helpers.hpp"

namespace
{

  using swerve_lqr::DareResult;
  using swerve_lqr::solveDare;
  using swerve_lqr::test::DareCase;

  struct PlantModel
  {
    Eigen::Matrix2d A;
    Eigen::Vector2d B;
  };

  PlantModel makePlant(double dt)
  {
    PlantModel plant;
    plant.A << 1.0, dt,
        0.0, 1.0;
    plant.B << 0.5 * dt * dt, dt;
    return plant;
  }

  // Right-hand side of the DARE: Q + A'PA - A'PB (R + B'PB)^-1 B'PA
  Eigen::Matrix2d riccatiMap(const PlantModel &plant, const Eigen::Matrix2d &P,
                             const DareCase &params)
  {
    const Eigen::Matrix2d Q = Eigen::Vector2d(params.q_pos, params.q_vel).asDiagonal();
    const double s = params.r_acc + plant.B.dot(P * plant.B);
    const Eigen::RowVector2d BtPA = plant.B.transpose() * P * plant.A;
    return Q + plant.A.transpose() * P * plant.A - (BtPA.transpose() * BtPA) / s;
  }

  // Independent reference: plain Riccati value iteration (linear convergence, no doubling).
  Eigen::RowVector2d iteratedGain(const DareCase &params)
  {
    const PlantModel plant = makePlant(params.dt);
    Eigen::Matrix2d P = Eigen::Vector2d(params.q_pos, params.q_vel).asDiagonal();
    for (int k = 0; k < 500000; ++k)
    {
      const Eigen::Matrix2d next = riccatiMap(plant, P, params);
      const bool converged =
          (next - P).cwiseAbs().maxCoeff() <= 1e-15 * next.cwiseAbs().maxCoeff();
      P = next;
      if (converged)
      {
        break;
      }
    }
    const double s = params.r_acc + plant.B.dot(P * plant.B);
    return (plant.B.transpose() * P * plant.A) / s;
  }

  Eigen::Matrix2d closedLoop(const DareResult &dare, double dt)
  {
    const PlantModel plant = makePlant(dt);
    return plant.A - plant.B * Eigen::RowVector2d(dare.kp, dare.kv);
  }

  class RiccatiCases : public ::testing::TestWithParam<DareCase>
  {
  };

  TEST_P(RiccatiCases, SatisfiesRiccati)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    const double residual =
        (riccatiMap(makePlant(params.dt), dare.P, params) - dare.P).norm() / dare.P.norm();
    EXPECT_LT(residual, 1e-10);
  }

  TEST_P(RiccatiCases, SymmetricPosDef)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    EXPECT_NEAR(dare.P(0, 1), dare.P(1, 0), 1e-12 * dare.P.norm());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(dare.P);
    EXPECT_GT(solver.eigenvalues().minCoeff(), 0.0);
  }

  TEST_P(RiccatiCases, ClosedLoopIsSchurStable)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    const Eigen::EigenSolver<Eigen::Matrix2d> solver(closedLoop(dare, params.dt));
    for (int i = 0; i < 2; ++i)
    {
      EXPECT_LT(std::abs(solver.eigenvalues()(i)), 1.0);
    }
    EXPECT_GT(dare.kp, 0.0);
    EXPECT_GT(dare.kv, 0.0);
  }

  TEST_P(RiccatiCases, MatchesValueIteration)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    const Eigen::RowVector2d k_ref = iteratedGain(params);
    EXPECT_NEAR(dare.kp, k_ref(0), 1e-8 * std::abs(k_ref(0)));
    EXPECT_NEAR(dare.kv, k_ref(1), 1e-8 * std::abs(k_ref(1)));
  }

  TEST_P(RiccatiCases, ConvergesInBudget)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    EXPECT_GE(dare.iterations, 1);
    EXPECT_LT(dare.iterations, 40);
  }

  TEST_P(RiccatiCases, DampingMatchesPoles)
  {
    const DareCase &params = GetParam();
    const DareResult dare = solveDare(params.dt, params.q_pos, params.q_vel, params.r_acc);
    const Eigen::EigenSolver<Eigen::Matrix2d> solver(closedLoop(dare, params.dt));
    const std::complex<double> z1 = solver.eigenvalues()(0);
    const std::complex<double> z2 = solver.eigenvalues()(1);

    // Map discrete poles to continuous s = ln(z) / dt and read off the damping ratio.
    double zeta_ref = 0.0;
    if (std::abs(z1.imag()) > 1e-12)
    {
      const std::complex<double> s = std::log(z1) / params.dt;
      zeta_ref = -s.real() / std::abs(s);
    }
    else
    {
      const double s1 = std::log(z1.real()) / params.dt;
      const double s2 = std::log(z2.real()) / params.dt;
      zeta_ref = -(s1 + s2) / (2.0 * std::sqrt(s1 * s2));
    }
    EXPECT_NEAR(dare.zeta, zeta_ref, 1e-9);
  }

  INSTANTIATE_TEST_SUITE_P(
      Weightings, RiccatiCases,
      ::testing::Values(
          DareCase{"SimulatorTranslation", 0.02, 18.0, 4.0, 1.0},
          DareCase{"SimulatorYaw", 0.02, 12.0, 2.6, 1.0},
          DareCase{"Aggressive", 0.02, 400.0, 1.0, 0.05},
          DareCase{"Overdamped", 0.02, 1.0, 10.0, 5.0},
          DareCase{"Fast200Hz", 0.005, 30.0, 3.0, 1.0},
          DareCase{"Slow10Hz", 0.1, 3.0, 1.0, 2.0}),
      [](const ::testing::TestParamInfo<DareCase> &param_info)
      { return param_info.param.name; });

} // namespace
