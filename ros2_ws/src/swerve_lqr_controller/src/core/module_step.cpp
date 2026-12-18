#include "swerve_lqr_controller/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  StepResult Kinematics::stepModules(
      const ChassisPose &current_pose,
      double prev_vx,
      double prev_vy,
      std::array<ModuleState, 4> &modules_io,
      const std::array<ModuleState, 4> &targets,
      double dt) const
  {
    const double max_d_ang = params_.slew_rate * dt;
    const double max_d_vel = params_.accel_limit * dt;

    for (std::size_t i = 0; i < 4; ++i)
    {
      const double d_ang = wrapAngle(targets[i].angle - modules_io[i].angle);
      modules_io[i].angle = wrapAngle(
          modules_io[i].angle + std::clamp(d_ang, -max_d_ang, max_d_ang));

      const double d_vel = targets[i].speed - modules_io[i].speed;
      modules_io[i].speed += std::clamp(d_vel, -max_d_vel, max_d_vel);
    }

    const ChassisTwist body = forwardKin(modules_io);

    double dx_w = 0.0;
    double dy_w = 0.0;
    const ChassisPose next_pose = expMapSE2(current_pose, body, dt, dx_w, dy_w);

    const double safe_dt = std::max(1e-6, dt);
    const double vx_w = dx_w / safe_dt;
    const double vy_w = dy_w / safe_dt;
    const double a_long = (std::hypot(vx_w, vy_w) - std::hypot(prev_vx, prev_vy)) / safe_dt;

    return StepResult{next_pose, body, vx_w, vy_w, body.omega, a_long};
  }

  void Kinematics::syncModules(
      double theta,
      double vx_world,
      double vy_world,
      double omega,
      std::array<ModuleState, 4> &modules_out) const
  {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double vbx = vx_world * c + vy_world * s;
    const double vby = -vx_world * s + vy_world * c;

    for (std::size_t i = 0; i < 4; ++i)
    {
      const double vix = vbx - omega * mounts_[i].ly;
      const double viy = vby + omega * mounts_[i].lx;
      const double speed = std::hypot(vix, viy);
      modules_out[i].speed = speed;
      if (speed > 1e-4)
      {
        modules_out[i].angle = std::atan2(viy, vix);
      }
    }
  }

} // namespace swerve_lqr
