#include "swerve_lqr_controller/lqr_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  LqrTracker::LqrTracker(const LqrParams &params)
      : params_(params), kinematics_(params.swerve)
  {
    setParams(params);
  }

  void LqrTracker::setParams(const LqrParams &params)
  {
    params_ = params;
    kinematics_.setParams(params_.swerve);
    dare_xy_ = solveDare(params_.dt, params_.q_pos, params_.q_vel, params_.r_acc);
    dare_yaw_ = solveDare(params_.dt, params_.q_yaw, params_.q_omega, params_.r_acc);
  }

  void LqrTracker::loadTraj(const Trajectory &trajectory)
  {
    traj_ = trajectory;
    resetState(0.0);
  }

  void LqrTracker::resetState(double s_hint)
  {
    s_proj_hint_ = s_hint;
    has_hint_ = true;
    a_cmd_x_ = 0.0;
    a_cmd_y_ = 0.0;
    finished_ = false;
  }

  std::vector<Waypoint2D> LqrTracker::predictPath(
      const RobotState2D &state,
      double horizon_s) const
  {
    std::vector<Waypoint2D> path;
    if (!trajLoaded() || finished_)
    {
      return path;
    }

    const int total_steps = std::max(12, static_cast<int>(std::lround(horizon_s / params_.dt)));
    path.reserve(static_cast<std::size_t>(total_steps / 2 + 2));
    path.push_back(Waypoint2D{state.x, state.y});

    const auto &goal = traj_.points.back();
    double pos_x = state.x, pos_y = state.y;
    double vel_x = state.vx, vel_y = state.vy;
    double acc_x = a_cmd_x_, acc_y = a_cmd_y_;
    double p_hint = s_proj_hint_;
    bool use_hint = has_hint_;

    for (int k = 0; k < total_steps; ++k)
    {
      const AccelResult accel = accelLaw(pos_x, pos_y, vel_x, vel_y, p_hint, use_hint);
      p_hint = accel.point.s;
      use_hint = true;

      limitJerk(acc_x, acc_y, accel.ax, accel.ay, accel.ref_point.yaw, acc_x, acc_y);
      vel_x += acc_x * params_.dt;
      vel_y += acc_y * params_.dt;

      if (params_.no_overshoot && !params_.loop_mode)
      {
        const double dist_g = std::hypot(goal.x - pos_x, goal.y - pos_y);
        const double eff_dist = (accel.s_rem < 0.35) ? dist_g : accel.s_rem;
        const double v_env =
            std::sqrt(2.0 * 0.88 * params_.profiler.a_dec * std::max(0.0, eff_dist));
        const double speed = std::hypot(vel_x, vel_y);
        if (speed > v_env && speed > 1e-5)
        {
          vel_x *= v_env / speed;
          vel_y *= v_env / speed;
        }
        const double gx = std::cos(goal.yaw), gy = std::sin(goal.yaw);
        const double past = (pos_x - goal.x) * gx + (pos_y - goal.y) * gy;
        const double v_along = vel_x * gx + vel_y * gy;
        if (accel.s_rem < 0.65 && past >= -0.01 && v_along > 0.0 && dist_g < 0.45)
        {
          vel_x -= v_along * gx;
          vel_y -= v_along * gy;
        }
      }

      pos_x += vel_x * params_.dt;
      pos_y += vel_y * params_.dt;
      if (k % 2 == 1 || k == total_steps - 1)
      {
        path.push_back(Waypoint2D{pos_x, pos_y});
      }
    }
    return path;
  }

} // namespace swerve_lqr
