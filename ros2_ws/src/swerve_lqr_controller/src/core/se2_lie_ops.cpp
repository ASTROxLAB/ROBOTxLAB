#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include <cmath>

namespace swerve_lqr
{

  double wrapAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  ChassisTwist logMapSE2(const ChassisTwist &desired_body, double dt)
  {
    if (std::abs(desired_body.omega) <= 1e-5 || dt <= 0.0)
    {
      return desired_body;
    }
    const double dth = desired_body.omega * dt;
    const double half_dth = 0.5 * dth;
    const double half_cot = (std::abs(half_dth) < 1e-5)
                                ? (1.0 - (half_dth * half_dth) / 3.0)
                                : (half_dth / std::tan(half_dth));

    return ChassisTwist{
        half_cot * desired_body.vx + half_dth * desired_body.vy,
        -half_dth * desired_body.vx + half_cot * desired_body.vy,
        desired_body.omega};
  }

  ChassisPose expMapSE2(
      const ChassisPose &start_pose,
      const ChassisTwist &body_twist,
      double dt,
      double &out_dx_world,
      double &out_dy_world)
  {
    const double dth = body_twist.omega * dt;
    double dxb = 0.0;
    double dyb = 0.0;

    if (std::abs(dth) < 1e-5)
    {
      dxb = (body_twist.vx - 0.5 * body_twist.vy * dth) * dt;
      dyb = (body_twist.vy + 0.5 * body_twist.vx * dth) * dt;
    }
    else
    {
      const double sin_d = std::sin(dth);
      const double cos_d = std::cos(dth);
      dxb = (body_twist.vx * sin_d - body_twist.vy * (1.0 - cos_d)) / body_twist.omega;
      dyb = (body_twist.vx * (1.0 - cos_d) + body_twist.vy * sin_d) / body_twist.omega;
    }

    const double c0 = std::cos(start_pose.theta);
    const double s0 = std::sin(start_pose.theta);
    out_dx_world = dxb * c0 - dyb * s0;
    out_dy_world = dxb * s0 + dyb * c0;

    return ChassisPose{
        start_pose.x + out_dx_world,
        start_pose.y + out_dy_world,
        wrapAngle(start_pose.theta + dth)};
  }

} // namespace swerve_lqr
