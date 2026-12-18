#include "swerve_lqr_controller/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  namespace
  {
    constexpr double kPi = 3.14159265358979323846;
  }

  Kinematics::Kinematics(const SwerveParams &params)
      : params_(params)
  {
    const double half_base = 0.5 * params_.wheelbase;
    const double half_track = 0.5 * params_.trackwidth;
    mounts_ = {{{"fl", +half_base, +half_track},
                {"fr", +half_base, -half_track},
                {"bl", -half_base, +half_track},
                {"br", -half_base, -half_track}}};
    buildMatrix();
  }

  Kinematics::Kinematics(
      const std::array<ModuleMount, 4> &mounts,
      const SwerveParams &params)
      : params_(params), mounts_(mounts)
  {
    buildMatrix();
  }

  void Kinematics::setParams(const SwerveParams &params)
  {
    const bool geom_changed =
        (params.wheelbase != params_.wheelbase) || (params.trackwidth != params_.trackwidth);
    params_ = params;
    if (geom_changed)
    {
      const double half_base = 0.5 * params_.wheelbase;
      const double half_track = 0.5 * params_.trackwidth;
      mounts_ = {{{"fl", +half_base, +half_track},
                  {"fr", +half_base, -half_track},
                  {"bl", -half_base, +half_track},
                  {"br", -half_base, -half_track}}};
      buildMatrix();
    }
  }

  void Kinematics::buildMatrix()
  {
    for (std::size_t i = 0; i < 4; ++i)
    {
      const int row_idx = static_cast<int>(2 * i);
      ik_matrix_(row_idx, 0) = 1.0;
      ik_matrix_(row_idx, 1) = 0.0;
      ik_matrix_(row_idx, 2) = -mounts_[i].ly;

      ik_matrix_(row_idx + 1, 0) = 0.0;
      ik_matrix_(row_idx + 1, 1) = 1.0;
      ik_matrix_(row_idx + 1, 2) = +mounts_[i].lx;
    }

    // Exact Moore-Penrose pseudoinverse: (M^T M)^-1 M^T
    const Eigen::Matrix3d MtM = ik_matrix_.transpose() * ik_matrix_;
    fk_pinv_ = MtM.ldlt().solve(ik_matrix_.transpose());
  }

  std::array<ModuleState, 4> Kinematics::inverseKin(
      const ChassisTwist &body_twist,
      const std::array<ModuleState, 4> &cur_modules,
      double dt) const
  {
    // 1. Exact SE(2) Log twist discretization
    const ChassisTwist twist = params_.desaturate
                                   ? logMapSE2(body_twist, dt)
                                   : body_twist;

    // 2. Raw kinematic wheel velocities & angles
    std::array<ModuleState, 4> raw_states;
    double max_speed = 0.0;
    for (std::size_t i = 0; i < 4; ++i)
    {
      const double vix = twist.vx - twist.omega * mounts_[i].ly;
      const double viy = twist.vy + twist.omega * mounts_[i].lx;
      const double speed = std::hypot(vix, viy);
      const double angle = (speed > 1e-4) ? std::atan2(viy, vix) : cur_modules[i].angle;
      max_speed = std::max(max_speed, speed);
      raw_states[i] = ModuleState{angle, speed};
    }

    // 3. WPILib Wheel Speed Desaturation FIRST (preserves exact ICR)
    if (params_.desaturate && max_speed > params_.wheel_v_max && max_speed > 1e-9)
    {
      const double scale = params_.wheel_v_max / max_speed;
      for (auto &state : raw_states)
      {
        state.speed *= scale;
      }
    }

    // 4. WPILib <= 90 deg Azimuth Optimization & Cosine Velocity Scaling AFTER desaturation
    std::array<ModuleState, 4> targets = raw_states;
    for (std::size_t i = 0; i < 4; ++i)
    {
      if (params_.azimuth_opt)
      {
        const double delta = wrapAngle(targets[i].angle - cur_modules[i].angle);
        if (std::abs(delta) > 0.5 * kPi)
        {
          targets[i].speed = -targets[i].speed;
          targets[i].angle = wrapAngle(targets[i].angle + kPi);
        }
      }
      if (params_.cosine_scale)
      {
        const double delta = wrapAngle(targets[i].angle - cur_modules[i].angle);
        targets[i].speed *= std::cos(delta);
      }
    }

    return targets;
  }

  ChassisTwist Kinematics::forwardKin(const std::array<ModuleState, 4> &modules) const
  {
    Eigen::Matrix<double, 8, 1> v_mods;
    for (std::size_t i = 0; i < 4; ++i)
    {
      const int row_idx = static_cast<int>(2 * i);
      v_mods(row_idx) = modules[i].speed * std::cos(modules[i].angle);
      v_mods(row_idx + 1) = modules[i].speed * std::sin(modules[i].angle);
    }
    const Eigen::Vector3d twist = fk_pinv_ * v_mods;
    return ChassisTwist{twist(0), twist(1), twist(2)};
  }

} // namespace swerve_lqr
