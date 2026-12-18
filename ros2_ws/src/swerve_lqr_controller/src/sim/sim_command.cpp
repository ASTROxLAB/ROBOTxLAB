#include "swerve_sim.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>

#include "swerve_lqr_controller/se2_lie_ops.hpp"

namespace swerve_lqr
{

  void SwerveSim::onModuleCmd(const sensor_msgs::msg::JointState::SharedPtr &message)
  {
    if (manual_override_ || x_locked_)
    {
      return;
    }

    static constexpr std::array<const char *, 4> kNames = {
        "fl_steer", "fr_steer", "bl_steer", "br_steer"};
    std::array<ModuleState, 4> incoming = targets_;
    for (std::size_t joint = 0; joint < message->name.size(); ++joint)
    {
      for (std::size_t wheel = 0; wheel < 4; ++wheel)
      {
        if (message->name[joint] == kNames[wheel])
        {
          if (joint < message->position.size())
          {
            incoming[wheel].angle = wrapAngle(message->position[joint]);
          }
          if (joint < message->velocity.size())
          {
            incoming[wheel].speed = message->velocity[joint];
          }
        }
      }
    }

    if (!has_mod_cmd_)
    {
      RCLCPP_INFO(
          get_logger(), "Following swerve_module_commands: one simulation step per command");
    }
    has_mod_cmd_ = true;
    mod_cmd_at_ = std::chrono::steady_clock::now();

    if (reset_hold_ticks_ > 0)
    {
      return;
    }

    if (paused_)
    {
      if (step_permit_ <= 0)
      {
        return;
      }
      --step_permit_;
      targets_ = incoming;
      // Step once and hold paused (do not publish fresh odom so controller stays paused).
      stepAndSend(true, false);
      return;
    }

    // Optional FIFO command bus latency simulation (0 ticks = immediate lockstep parity)
    if (cmd_latency_ticks_ <= 0)
    {
      targets_ = incoming;
    }
    else
    {
      cmd_delay_queue_.push_back(incoming);
      if (static_cast<int>(cmd_delay_queue_.size()) > cmd_latency_ticks_)
      {
        targets_ = cmd_delay_queue_.front();
        cmd_delay_queue_.pop_front();
      }
    }

    stepAndSend(true, true);
  }

  void SwerveSim::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr &message)
  {
    if (manual_override_ || x_locked_ || has_mod_cmd_)
    {
      return; // Prefer explicit 4-wheel module commands or manual override when active
    }
    const ChassisTwist body{message->linear.x, message->linear.y, message->angular.z};
    targets_ = kinematics_.inverseKin(body, modules_, sim_dt_);
    if (!has_cmd_vel_)
    {
      has_cmd_vel_ = true;
      cmd_vel_t0_ = std::chrono::steady_clock::now();
    }
  }

  void SwerveSim::onSimTimer()
  {
    const auto stamp = now();
    const auto t = std::chrono::steady_clock::now();

    // Sample onboard host CPU / thermal / RAM metrics at 1 Hz so 50-100 Hz sim loop stays < 20 us
    if (std::chrono::duration<double>(t - last_health_at_).count() >= 1.0)
    {
      latest_health_ = health_sampler_.sample(active_device_);
      last_health_at_ = t;
    }

    // Post-reset settle ticks: drain any stale command before kicking off the fresh run
    if (reset_hold_ticks_ > 0)
    {
      --reset_hold_ticks_;
      sendTf(stamp);
      sendJointStates(stamp);
      if ((tick_count_++ % static_cast<std::size_t>(marker_stride_)) == 0)
      {
        sendMarkers(stamp);
      }
      sendStatus();
      if (reset_hold_ticks_ == 0 && !paused_)
      {
        mod_cmd_at_ = t;
        sendOdom(stamp);
        sendModules(stamp);
      }
      return;
    }

    // X-Lock defense stance: step steering turrets toward +-45 deg and hold speed=0
    if (x_locked_)
    {
      constexpr double kQuarterPi = 0.7853981633974483;
      targets_[0] = ModuleState{+kQuarterPi, 0.0};
      targets_[1] = ModuleState{-kQuarterPi, 0.0};
      targets_[2] = ModuleState{-kQuarterPi, 0.0};
      targets_[3] = ModuleState{+kQuarterPi, 0.0};
      stepAndSend(!paused_, false);
      return;
    }

    // Interactive Manual Holonomic Teleop Override from Control Panel virtual pad
    if (manual_override_)
    {
      if (paused_)
      {
        sendTf(stamp);
        sendJointStates(stamp);
        if ((tick_count_++ % static_cast<std::size_t>(marker_stride_)) == 0)
        {
          sendMarkers(stamp);
        }
        sendStatus();
        return;
      }
      const double age = std::chrono::duration<double>(t - manual_cmd_at_).count();
      const ChassisTwist cmd = (age < 0.45) ? manual_twist_ : ChassisTwist{0.0, 0.0, 0.0};
      targets_ = kinematics_.inverseKin(cmd, modules_, sim_dt_);
      finished_ = false;
      stepAndSend(true, true);
      return;
    }

    if (paused_)
    {
      // Fallback if single-step was requested while controller node wasn't responsive
      if (step_permit_ > 0 &&
          std::chrono::duration<double>(t - step_req_at_).count() > 0.16)
      {
        step_permit_ = 0;
        stepAndSend(true, false);
        return;
      }
      if (impulse_flash_ > 0.0)
      {
        impulse_flash_ = std::max(0.0, impulse_flash_ - sim_dt_ * 2.5);
      }
      sendTf(stamp);
      sendJointStates(stamp);
      if ((tick_count_++ % static_cast<std::size_t>(marker_stride_)) == 0)
      {
        sendMarkers(stamp);
      }
      sendStatus();
      return;
    }

    if (has_mod_cmd_)
    {
      const auto silence = std::chrono::duration<double>(t - mod_cmd_at_).count();
      if (silence > 0.5)
      {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No swerve_module_commands for %.1f s: holding the robot still", silence);
        stepAndSend(false, true);
      }
      return;
    }

    const std::chrono::duration<double> delay(3.0 * sim_dt_);
    stepAndSend(has_cmd_vel_ && t - cmd_vel_t0_ > delay, true);
  }

  void SwerveSim::stepAndSend(bool step, bool publish_odom)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto stamp = now();
    if (impulse_flash_ > 0.0)
    {
      impulse_flash_ = std::max(0.0, impulse_flash_ - sim_dt_ * 2.5);
    }

    if (step && (!finished_ || manual_override_ || x_locked_))
    {
      std::array<double, 4> prev_angles{};
      std::array<ModuleState, 4> effective_targets = targets_;
      for (std::size_t i = 0; i < 4; ++i)
      {
        prev_angles[i] = modules_[i].angle;
        if (drive_gain_ != 1.0)
        {
          effective_targets[i].speed *= drive_gain_;
        }
      }

      const StepResult result = kinematics_.stepModules(
          pose_, vx_world_, vy_world_, modules_, effective_targets, sim_dt_);
      pose_ = result.pose;
      vx_world_ = result.vx_world;
      vy_world_ = result.vy_world;
      omega_ = result.omega;
      a_long_ = result.a_long;
      if (!x_locked_)
      {
        sim_time_ += sim_dt_;
      }

      for (std::size_t i = 0; i < 4; ++i)
      {
        steer_vel_[i] = wrapAngle(modules_[i].angle - prev_angles[i]) / sim_dt_;
        wheel_spin_[i] += (modules_[i].speed / wheel_radius_) * sim_dt_;
      }

      if (trail_.empty() ||
          std::hypot(pose_.x - trail_.back().x, pose_.y - trail_.back().y) >= 0.04)
      {
        trail_.push_back(Waypoint2D{pose_.x, pose_.y});
        if (trail_.size() > 2500)
        {
          trail_.erase(trail_.begin(), trail_.begin() + 500);
        }
      }

      if (!x_locked_)
      {
        updateStats();
      }
    }
    else if (finished_)
    {
      a_long_ = 0.0;
      steer_vel_.fill(0.0);
    }

    last_step_us_ =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();

    if (publish_odom)
    {
      sendOdom(stamp);
    }
    else
    {
      sendTf(stamp);
    }
    sendModules(stamp);
    sendJointStates(stamp);
    sendStatus();
    if ((tick_count_++ % static_cast<std::size_t>(marker_stride_)) == 0)
    {
      sendMarkers(stamp);
    }

    if (exit_ticks_ > 0 && --exit_ticks_ == 0)
    {
      RCLCPP_INFO(get_logger(), "exit_on_goal: run complete, shutting down");
      rclcpp::shutdown();
    }
  }

} // namespace swerve_lqr
