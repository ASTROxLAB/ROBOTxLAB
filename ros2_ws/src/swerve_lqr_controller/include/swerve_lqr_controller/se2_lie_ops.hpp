#pragma once

namespace swerve_lqr
{

  struct ChassisTwist
  {
    double vx{0.0};
    double vy{0.0};
    double omega{0.0};
  };

  struct ChassisPose
  {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
  };

  /**
   * @brief Maps an angle into [-pi, pi].
   */
  double wrapAngle(double angle);

  /**
   * @brief Exact SE(2) Logarithm (WPILib ChassisSpeeds.discretize) pre-compensating
   *        2nd-order continuous rotation skew over dt.
   */
  ChassisTwist logMapSE2(const ChassisTwist &desired_body, double dt);

  /**
   * @brief Exact SE(2) Exponential map integrating constant body twist over dt.
   */
  ChassisPose expMapSE2(
      const ChassisPose &start_pose,
      const ChassisTwist &body_twist,
      double dt,
      double &out_dx_world,
      double &out_dy_world);

} // namespace swerve_lqr
