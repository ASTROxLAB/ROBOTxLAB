#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/se2_lie_ops.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  LqrOutput LqrTracker::computeCmd(
      const RobotState2D &state,
      const std::array<ModuleState, 4> &cur_modules)
  {
    LqrOutput output;
    if (!trajLoaded())
    {
      output.cmd_body = ChassisTwist{0.0, 0.0, 0.0};
      output.module_cmds = kinematics_.inverseKin(output.cmd_body, cur_modules, params_.dt);
      return output;
    }

    const auto &goal = traj_.points.back();
    output.dist_goal = std::hypot(goal.x - state.x, goal.y - state.y);

    if (finished_)
    {
      output.cmd_body = ChassisTwist{0.0, 0.0, 0.0};
      output.module_cmds = kinematics_.inverseKin(output.cmd_body, cur_modules, params_.dt);
      output.s_proj = traj_.total_s;
      output.finished = true;
      return output;
    }

    const AccelResult accel = accelLaw(
        state.x, state.y, state.vx, state.vy, s_proj_hint_, has_hint_);

    // Loop mode on an open path: once the robot reaches the end it is put back at the start
    // (swerve_sim_node and the browser simulator both do this), which shows up here as the
    // projection jumping from the end of the path back to its beginning. Restart the jerk
    // limiter from zero, as the browser does, instead of carrying the end-of-path acceleration.
    if (params_.loop_mode && !traj_.is_closed && has_hint_ &&
        (s_proj_hint_ - accel.point.s) > 0.5 * traj_.total_s)
    {
      a_cmd_x_ = 0.0;
      a_cmd_y_ = 0.0;
    }
    s_proj_hint_ = accel.point.s;
    has_hint_ = true;

    output.s_proj = accel.point.s;
    output.ey = accel.ey;
    output.v_ref = accel.point.v_ref;
    output.in_terminal = accel.in_terminal;

    const bool periodic = traj_.is_closed && params_.loop_mode;
    const HeadingState h_des = headingRef(
        accel.ref_point, traj_.total_s, params_.heading_mode,
        params_.max_omega, params_.max_alpha, periodic);
    const double e_th = wrapAngle(state.theta - h_des.theta);
    output.e_theta = e_th;
    output.omega_ref = h_des.omega_ref;

    // Check goal arrival before commanding
    const double speed = std::hypot(state.vx, state.vy);
    if (!params_.loop_mode &&
        output.dist_goal < params_.goal_pos_tol &&
        speed < params_.goal_vel_tol &&
        accel.s_rem < 0.25)
    {
      finished_ = true;
      a_cmd_x_ = 0.0;
      a_cmd_y_ = 0.0;
      output.finished = true;
      output.cmd_body = ChassisTwist{0.0, 0.0, 0.0};
      output.module_cmds = kinematics_.inverseKin(output.cmd_body, cur_modules, params_.dt);
      return output;
    }

    limitJerk(a_cmd_x_, a_cmd_y_, accel.ax, accel.ay, accel.ref_point.yaw, a_cmd_x_, a_cmd_y_);
    output.a_cmd_x = a_cmd_x_;
    output.a_cmd_y = a_cmd_y_;

    double vx_cmd = state.vx + a_cmd_x_ * params_.dt;
    double vy_cmd = state.vy + a_cmd_y_ * params_.dt;

    // Zero-Overshoot terminal braking envelope + goal tangent-plane barrier
    if (params_.no_overshoot && !params_.loop_mode)
    {
      const double eff_dist = (accel.s_rem < 0.35) ? output.dist_goal : accel.s_rem;
      const double v_env = std::sqrt(2.0 * 0.88 * params_.profiler.a_dec * std::max(0.0, eff_dist));
      const double spd_cmd = std::hypot(vx_cmd, vy_cmd);
      if (spd_cmd > v_env && spd_cmd > 1e-5)
      {
        vx_cmd *= v_env / spd_cmd;
        vy_cmd *= v_env / spd_cmd;
      }

      const double gx = std::cos(goal.yaw);
      const double gy = std::sin(goal.yaw);
      const double signed_past = (state.x - goal.x) * gx + (state.y - goal.y) * gy;
      const double v_along_goal = vx_cmd * gx + vy_cmd * gy;
      if (accel.s_rem < 0.65 && signed_past >= -0.01 && v_along_goal > 0.0 &&
          output.dist_goal < 0.55)
      {
        vx_cmd -= v_along_goal * gx;
        vy_cmd -= v_along_goal * gy;
      }
    }

    // Yaw LQR with optional omega_ref + alpha_ref feedforward
    const double omega_ref = params_.feedforward ? h_des.omega_ref : 0.0;
    const double alpha_ref = params_.feedforward ? h_des.alpha_ref : 0.0;
    const double alpha_cmd = std::clamp(
        alpha_ref - dare_yaw_.kp * e_th - dare_yaw_.kv * (state.omega - omega_ref),
        -params_.max_alpha, params_.max_alpha);
    const double omega_cmd = std::clamp(
        state.omega + alpha_cmd * params_.dt, -params_.max_omega, params_.max_omega);

    // Rotate world velocity command into robot body frame
    const double c = std::cos(state.theta);
    const double s = std::sin(state.theta);
    output.cmd_body = ChassisTwist{
        vx_cmd * c + vy_cmd * s,
        -vx_cmd * s + vy_cmd * c,
        omega_cmd};
    output.module_cmds = kinematics_.inverseKin(output.cmd_body, cur_modules, params_.dt);
    return output;
  }

} // namespace swerve_lqr
