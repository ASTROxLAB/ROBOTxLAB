#pragma once

#include <Eigen/Dense>

namespace swerve_lqr
{

  struct DareResult
  {
    double kp{0.0};
    double kv{0.0};
    double zeta{0.0}; // Exact discrete-time closed-loop damping ratio
    int iterations{0};
    Eigen::Matrix2d P{Eigen::Matrix2d::Zero()};
  };

  /**
   * @brief Exact 2x2 Structure-Preserving Doubling Algorithm (SDA) solver for the
   *        discrete-time double-integrator Algebraic Riccati Equation:
   *          A_d = [[1, dt], [0, 1]],  B_d = [[0.5*dt^2], [dt]]
   *          Q = diag(q_pos, q_vel),   R = r_acc
   */
  DareResult solveDare(
      double dt,
      double q_pos,
      double q_vel,
      double r_acc,
      int max_iters = 40,
      double tolerance = 1e-10);

} // namespace swerve_lqr
