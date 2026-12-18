#pragma once

// Deterministic closed-loop harness: LqrTracker driving the Kinematics plant (finite module
// slew / drive acceleration + SE(2) exponential integration).
//
// The step order and the metrics mirror stepLqrRobot() in LQRxSWERVE.html so results can be
// compared one-to-one with the browser simulator, including the browser's loop-mode restart
// on open tracks (the robot is put back on the start pose once it reaches the end; the
// swerve_sim_node does the same). One deliberate difference: the C++ controller checks goal
// arrival at the start of the tick that follows the plant step (it only sees measured state),
// so t_finish_s is exactly one control period later than the browser's finishTime.

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>

#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/track_preset.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr::test
{

  struct LoopConfig
  {
    std::string track{"scurve"};
    HeadingMode heading{HeadingMode::Tangent};
    bool loop_mode{false};
    double max_time_s{60.0};
    // Optional edits applied to the default (browser-simulator) parameters.
    std::function<void(LqrParams &)> tweak{};
    // Time of an optional disturbance impulse: +0.45 m lateral shift, +0.9 m/s lateral
    // velocity, +25 deg yaw and +1.2 rad/s yaw rate (applyDisturbanceImpulse in the HTML).
    double kick_time_s{-1.0};
  };

  struct LoopMetrics
  {
    bool finished{false};
    double t_finish_s{0.0};
    double sim_time_s{0.0};
    std::size_t samples{0};
    double rmse_ey{0.0};
    double peak_ey{0.0};
    double overshoot{0.0};
    double stop_err_mm{0.0};
    double heading_rms{0.0};
    double heading_peak{0.0};
    double max_wheel_v{0.0};
    double distance{0.0};
    int laps{0}; // loop mode: completed laps (seam crossings or open-track restarts)
    ChassisPose final_pose{};
    double total_s{0.0};
  };

  inline LoopMetrics simulateRun(const LoopConfig &config)
  {
    LqrParams params;
    params.heading_mode = config.heading;
    params.loop_mode = config.loop_mode;
    params.profiler.stop_at_goal = !config.loop_mode;
    if (config.tweak)
    {
      config.tweak(params);
    }

    const PresetTrack preset = presetTrack(config.track);
    const Trajectory traj =
        buildTraj(preset.waypoints, params.profiler, preset.is_closed, 30);

    LqrTracker controller(params);
    controller.loadTraj(traj);
    const Kinematics plant(params.swerve);

    const bool periodic = traj.is_closed && params.loop_mode;
    const TrajPoint &p0 = traj.points.front();
    const TrajPoint &goal = traj.points.back();
    const HeadingState h0 = headingRef(
        p0, traj.total_s, params.heading_mode, params.max_omega, params.max_alpha, periodic);

    ChassisPose pose{p0.x, p0.y, h0.theta};
    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;
    std::array<ModuleState, 4> modules{};
    if (params.loop_mode)
    {
      vx = p0.v_ref * std::cos(p0.yaw);
      vy = p0.v_ref * std::sin(p0.yaw);
      omega = h0.omega_ref;
      plant.syncModules(pose.theta, vx, vy, omega, modules);
    }

    LoopMetrics metrics;
    metrics.total_s = traj.total_s;
    double sum_ey_sq = 0.0;
    double sum_head_sq = 0.0;
    double last_s_proj = 0.0;
    double prev_s_proj = 0.0;
    bool kicked = false;
    double t = 0.0;

    while (t < config.max_time_s - 1e-9)
    {
      if (!kicked && config.kick_time_s >= 0.0 && t >= config.kick_time_s)
      {
        kicked = true;
        const TrajPoint point = sampleByS(traj, last_s_proj, periodic);
        const double nx = -std::sin(point.yaw);
        const double ny = std::cos(point.yaw);
        pose.x += nx * 0.45;
        pose.y += ny * 0.45;
        vx += nx * 0.9;
        vy += ny * 0.9;
        pose.theta = wrapAngle(pose.theta + 0.44);
        omega += 1.2;
        plant.syncModules(pose.theta, vx, vy, omega, modules);
      }

      const RobotState2D state{pose.x, pose.y, pose.theta, vx, vy, omega};
      const LqrOutput output = controller.computeCmd(state, modules);
      if (output.finished)
      {
        metrics.finished = true;
        metrics.t_finish_s = t;
        metrics.stop_err_mm = output.dist_goal * 1000.0;
        break;
      }
      last_s_proj = output.s_proj;
      for (const auto &target : output.module_cmds)
      {
        metrics.max_wheel_v = std::max(metrics.max_wheel_v, std::abs(target.speed));
      }

      const StepResult step =
          plant.stepModules(pose, vx, vy, modules, output.module_cmds, params.dt);
      metrics.distance += std::hypot(step.pose.x - pose.x, step.pose.y - pose.y);
      pose = step.pose;
      vx = step.vx_world;
      vy = step.vy_world;
      omega = step.omega;
      t += params.dt;

      // Metrics, identical to stepLqrRobot(): cross-track error of the pre-step projection,
      // overshoot from the post-step position against the pre-step distance / arc remaining.
      const double s_rem = std::max(0.0, traj.total_s - output.s_proj);
      if (!params.loop_mode)
      {
        const double past =
            (pose.x - goal.x) * std::cos(goal.yaw) + (pose.y - goal.y) * std::sin(goal.yaw);
        if (past > 0.0 && output.dist_goal < 1.5 && s_rem < 1.2)
        {
          metrics.overshoot = std::max(metrics.overshoot, past);
        }
      }

      // Loop mode, open track: restart from the start pose at the start speed (browser parity).
      bool restarted = false;
      if (params.loop_mode && !traj.is_closed && s_rem < 0.15)
      {
        restarted = true;
        ++metrics.laps;
        pose = ChassisPose{p0.x, p0.y, h0.theta};
        vx = p0.v_ref * std::cos(p0.yaw);
        vy = p0.v_ref * std::sin(p0.yaw);
        omega = h0.omega_ref;
        plant.syncModules(pose.theta, vx, vy, omega, modules);
      }
      // Loop mode, closed track: a lap is complete when the projection crosses the seam.
      if (periodic && output.s_proj < prev_s_proj - 0.5 * traj.total_s)
      {
        ++metrics.laps;
      }
      prev_s_proj = output.s_proj;

      ++metrics.samples;
      sum_ey_sq += output.ey * output.ey;
      metrics.peak_ey = std::max(metrics.peak_ey, std::abs(output.ey));
      const TrajPoint ref_point = sampleByS(traj, restarted ? 0.0 : output.s_proj, periodic);
      const HeadingState head_ref = headingRef(ref_point, traj.total_s, params.heading_mode,
                                               params.max_omega, params.max_alpha, periodic);
      const double e_head = std::abs(wrapAngle(pose.theta - head_ref.theta));
      sum_head_sq += e_head * e_head;
      metrics.heading_peak = std::max(metrics.heading_peak, e_head);
    }

    metrics.sim_time_s = t;
    const double n = static_cast<double>(std::max<std::size_t>(1, metrics.samples));
    metrics.rmse_ey = std::sqrt(sum_ey_sq / n);
    metrics.heading_rms = std::sqrt(sum_head_sq / n);
    metrics.final_pose = pose;
    return metrics;
  }

} // namespace swerve_lqr::test
