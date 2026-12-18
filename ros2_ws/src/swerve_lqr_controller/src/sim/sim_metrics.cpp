#include "swerve_sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "swerve_lqr_controller/se2_lie_ops.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"

namespace swerve_lqr
{

  int SwerveSim::classifyPhase(double curvature, double s_rem) const
  {
    if (paused_)
    {
      return 5; // PAUSED
    }
    if (finished_ && !manual_override_)
    {
      return 4; // GOAL
    }
    const bool in_terminal = !loop_mode_ && !manual_override_ && s_rem < 1.2;
    if (in_terminal && a_long_ < -0.15)
    {
      return 3; // BRAKING
    }
    if (a_long_ < -0.22)
    {
      return 3; // BRAKING
    }
    if (std::abs(curvature) > 0.25)
    {
      return 2; // CORNER
    }
    if (a_long_ > 0.22)
    {
      return 0; // ACCEL
    }
    return 1; // CRUISE
  }

  void SwerveSim::updateStats()
  {
    const bool periodic = ref_traj_.is_closed && loop_mode_;
    const double prev_s = s_hint_;
    const auto proj = projectOnto(pose_.x, pose_.y, ref_traj_, s_hint_, true, periodic);
    s_hint_ = proj.point.s;
    cur_proj_x_ = proj.point.x;
    cur_proj_y_ = proj.point.y;
    const double s_rem = periodic ? 1e9 : std::max(0.0, ref_traj_.total_s - proj.point.s);

    cur_ey_ = proj.ey;
    cur_v_ref_ = proj.point.v_ref;

    const auto h_ref = headingRef(proj.point, ref_traj_.total_s, yaw_mode_, 4.0, 8.0, periodic);
    cur_e_theta_ = wrapAngle(pose_.theta - h_ref.theta);
    cur_omega_ref_ = h_ref.omega_ref;

    if (manual_override_)
    {
      const auto &goal = ref_traj_.points.back();
      cur_dist_goal_ = std::hypot(goal.x - pose_.x, goal.y - pose_.y);
      phase_code_ = classifyPhase(proj.point.kappa, s_rem);
      return;
    }

    samples_++;
    sum_ey_sq_ += proj.ey * proj.ey;
    peak_ey_ = std::max(peak_ey_, std::abs(proj.ey));

    if (loop_mode_)
    {
      cur_dist_goal_ = s_rem;
      phase_code_ = classifyPhase(proj.point.kappa, s_rem);
      updateLaps(proj.ey, periodic && proj.point.s < prev_s - 0.5 * ref_traj_.total_s, s_rem);
      return;
    }

    const auto &goal = ref_traj_.points.back();
    const double dist_goal = std::hypot(goal.x - pose_.x, goal.y - pose_.y);
    cur_dist_goal_ = dist_goal;

    const double past =
        (pose_.x - goal.x) * std::cos(goal.yaw) + (pose_.y - goal.y) * std::sin(goal.yaw);
    if (past > 0.0 && dist_goal < 1.5 && s_rem < 1.2)
    {
      overshoot_ = std::max(overshoot_, past);
    }

    const double speed = std::hypot(vx_world_, vy_world_);
    if (dist_goal < 0.04 && speed < 0.05 && s_rem < 0.25 && !finished_)
    {
      finished_ = true;
      vx_world_ = 0.0;
      vy_world_ = 0.0;
      omega_ = 0.0;
      a_long_ = 0.0;
      steer_vel_.fill(0.0);
      for (auto &state : modules_)
      {
        state.speed = 0.0;
      }
      targets_ = modules_;

      const double rmse =
          std::sqrt(sum_ey_sq_ / static_cast<double>(std::max<std::size_t>(1, samples_)));
      RCLCPP_INFO(
          get_logger(),
          "=== RUN COMPLETE [%s] === duration=%.2fs | RMSE=%.4fm | peak|ey|=%.4fm | "
          "overshoot=%.4fm | final_stop=%.1fmm",
          preset_.c_str(), sim_time_, rmse, peak_ey_, overshoot_, dist_goal * 1000.0);
      if (auto_exit_)
      {
        exit_ticks_ = std::max(1, static_cast<int>(std::lround(1.0 / sim_dt_)));
      }
    }
    phase_code_ = classifyPhase(proj.point.kappa, s_rem);
  }

  void SwerveSim::updateLaps(double ey, bool crossed_seam, double s_rem)
  {
    lap_samples_++;
    lap_ey_sq_ += ey * ey;
    lap_peak_ey_ = std::max(lap_peak_ey_, std::abs(ey));

    const bool at_open_end = !ref_traj_.is_closed && s_rem < 0.15;
    if (!crossed_seam && !at_open_end)
    {
      return;
    }
    ++laps_;
    RCLCPP_INFO(
        get_logger(), "=== LAP %d [%s] === lap_time=%.2fs | RMSE=%.4fm | peak|ey|=%.4fm",
        laps_, preset_.c_str(), sim_time_ - lap_start_,
        std::sqrt(lap_ey_sq_ / static_cast<double>(lap_samples_)), lap_peak_ey_);
    lap_start_ = sim_time_;
    lap_samples_ = 0;
    lap_ey_sq_ = 0.0;
    lap_peak_ey_ = 0.0;
    if (at_open_end)
    {
      placeAtStart();
      trail_.clear();
      trail_.push_back(Waypoint2D{pose_.x, pose_.y});
    }
  }

} // namespace swerve_lqr
