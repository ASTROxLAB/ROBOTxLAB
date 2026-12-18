#include "swerve_sim.hpp"

// ============================================================================
// Module: sim/sim_services.cpp
// Purpose: Interactive ROS 2 simulation service handlers (pause, step, reset,
//          disturbance impulse, clear trail, custom spline waypoints, X-Lock)
//          and interactive topic handlers (/initialpose, /clicked_point, teleop).
// ============================================================================

#include <chrono>
#include <cmath>
#include <string>

#if __has_include(<tf2/LinearMath/Matrix3x3.hpp>)
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#endif

#include "swerve_lqr_controller/se2_lie_ops.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"

namespace swerve_lqr
{

  void SwerveSim::onSetPaused(
      const std_srvs::srv::SetBool::Request::SharedPtr &req,
      std_srvs::srv::SetBool::Response::SharedPtr &res)
  {
    paused_ = req->data;
    step_permit_ = 0;
    if (!paused_)
    {
      if (finished_ && !loop_mode_ && !manual_override_)
      {
        resetRun(true);
        res->success = true;
        res->message = "Restarted completed run";
        return;
      }
      mod_cmd_at_ = std::chrono::steady_clock::now();
      const auto stamp = now();
      sendOdom(stamp);
      sendModules(stamp);
      sendJointStates(stamp);
      sendMarkers(stamp);
      sendStatus();
      res->success = true;
      res->message = "Simulation resumed";
    }
    else
    {
      phase_code_ = 5;
      sendStatus();
      res->success = true;
      res->message = "Simulation paused";
    }
  }

  void SwerveSim::onStepSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    if (finished_ && !loop_mode_ && !manual_override_)
    {
      res->success = false;
      res->message = "Run already at goal; click Reset first";
      return;
    }

    paused_ = true;
    phase_code_ = 5;

    if (!manual_override_ && !x_locked_ && has_mod_cmd_)
    {
      step_permit_ = 1;
      step_req_at_ = std::chrono::steady_clock::now();
      const auto stamp = now();
      sendOdom(stamp);
      sendModules(stamp);
      res->success = true;
      res->message = "Stepped +1 tick (" +
                     std::to_string(static_cast<int>(std::lround(sim_dt_ * 1000.0))) + " ms)";
      return;
    }

    stepAndSend(true, false);
    res->success = true;
    res->message = "Stepped +1 plant tick";
  }

  void SwerveSim::onResetSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    resetRun(true);
    res->success = true;
    res->message = "Simulation reset to start of '" + preset_ + "'";
  }

  void SwerveSim::onStopSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    paused_ = true;
    if (manual_override_)
    {
      set_parameter(rclcpp::Parameter("manual_override", false));
    }
    resetRun(true);
    phase_code_ = 5;
    sendStatus();
    res->success = true;
    res->message = "Stopped simulation and returned to standby on '" + preset_ + "'";
  }

  void SwerveSim::onShutdownSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    res->success = true;
    res->message = "Shutting down ROS 2 simulation stack...";
    RCLCPP_INFO(get_logger(), "Shutdown requested from Web Control Panel");
    if (!shutdown_timer_)
    {
      shutdown_timer_ = create_wall_timer(
          std::chrono::milliseconds(100),
          [this]() {
            if (shutdown_timer_)
            {
              shutdown_timer_->cancel();
            }
            rclcpp::shutdown();
          });
    }
  }

  void SwerveSim::onPerturbSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    if (finished_ && !manual_override_)
    {
      res->success = false;
      res->message = "Run already finished; reset before injecting disturbance";
      return;
    }

    const bool periodic = ref_traj_.is_closed && loop_mode_;
    const auto pt = sampleByS(ref_traj_, s_hint_, periodic);
    const double nx = -std::sin(pt.yaw);
    const double ny = std::cos(pt.yaw);

    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double yaw_rad = perturb_yaw_deg_ * kDegToRad;

    pose_.x += nx * perturb_lat_m_;
    pose_.y += ny * perturb_lat_m_;
    vx_world_ += nx * (2.0 * perturb_lat_m_);
    vy_world_ += ny * (2.0 * perturb_lat_m_);
    pose_.theta = wrapAngle(pose_.theta + yaw_rad);
    omega_ += yaw_rad * (1.2 / 0.4363323129985824);
    kinematics_.syncModules(pose_.theta, vx_world_, vy_world_, omega_, modules_);
    targets_ = modules_;
    impulse_flash_ = 1.0;

    const auto stamp = now();
    sendTf(stamp);
    sendJointStates(stamp);
    sendMarkers(stamp);
    sendStatus();

    RCLCPP_INFO(
        get_logger(), "Injected disturbance impulse (%+.2f m lateral, %+.1f deg yaw)",
        perturb_lat_m_, perturb_yaw_deg_);
    res->success = true;
    res->message = "Disturbance impulse injected";
  }

  void SwerveSim::onClearTrailSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    trail_.clear();
    trail_.push_back(Waypoint2D{pose_.x, pose_.y});
    sendMarkers(now());
    res->success = true;
    res->message = "Cleared driven trajectory trail";
  }

  void SwerveSim::onPopWaypointSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    if (custom_waypoints_.empty())
    {
      res->success = false;
      res->message = "No staged custom waypoints to undo";
      return;
    }
    custom_waypoints_.pop_back();
    sendMarkers(now());
    sendStatus();
    res->success = true;
    res->message = "Removed last staged waypoint (" +
                   std::to_string(custom_waypoints_.size()) + " remaining)";
  }

  void SwerveSim::onClearWaypointsSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    custom_waypoints_.clear();
    sendMarkers(now());
    sendStatus();
    res->success = true;
    res->message = "Cleared custom waypoints";
  }

  void SwerveSim::onApplyWaypointsSrv(
      const std_srvs::srv::Trigger::Request::SharedPtr &,
      std_srvs::srv::Trigger::Response::SharedPtr &res)
  {
    if (custom_waypoints_.size() < 2)
    {
      res->success = false;
      res->message = "Add at least 2 waypoints (Web App or RViz Publish Point) first";
      return;
    }
    active_custom_waypoints_ = custom_waypoints_;
    const auto &first = active_custom_waypoints_.front();
    const auto &last = active_custom_waypoints_.back();
    active_custom_closed_ = (active_custom_waypoints_.size() >= 4) &&
                            (std::hypot(first.x - last.x, first.y - last.y) < 0.45);
    if (active_custom_closed_)
    {
      active_custom_waypoints_.pop_back();
    }
    custom_waypoints_.clear();
    if (preset_ != "custom")
    {
      set_parameter(rclcpp::Parameter("preset", "custom"));
    }
    else
    {
      resetRun(true);
    }

    RCLCPP_INFO(
        get_logger(), "Applied custom path (%zu waypoints, %.2f m, closed=%s)",
        active_custom_waypoints_.size(), ref_traj_.total_s,
        ref_traj_.is_closed ? "true" : "false");
    res->success = true;
    res->message = "Applied custom path";
  }

  void SwerveSim::onXLockSrv(
      const std_srvs::srv::SetBool::Request::SharedPtr &req,
      std_srvs::srv::SetBool::Response::SharedPtr &res)
  {
    x_locked_ = req->data;
    if (x_locked_)
    {
      constexpr double kQuarterPi = 0.7853981633974483;
      targets_[0] = ModuleState{+kQuarterPi, 0.0};
      targets_[1] = ModuleState{-kQuarterPi, 0.0};
      targets_[2] = ModuleState{-kQuarterPi, 0.0};
      targets_[3] = ModuleState{+kQuarterPi, 0.0};
      res->success = true;
      res->message = "Engaged 45-deg X-Lock defense brake";
    }
    else
    {
      if (!paused_ && !manual_override_)
        sendOdom(now());
      res->success = true;
      res->message = "Released X-Lock brake";
    }
    sendStatus();
  }

  void SwerveSim::onManualCmdVel(const geometry_msgs::msg::Twist::SharedPtr &message)
  {
    manual_twist_ = ChassisTwist{message->linear.x, message->linear.y, message->angular.z};
    manual_cmd_at_ = std::chrono::steady_clock::now();
  }

  void SwerveSim::onInitialPose(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr &message)
  {
    const auto &p = message->pose.pose.position;
    const auto &q = message->pose.pose.orientation;
    tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);

    pose_ = ChassisPose{p.x, p.y, yaw};
    vx_world_ = 0.0;
    vy_world_ = 0.0;
    omega_ = 0.0;
    a_long_ = 0.0;
    cmd_delay_queue_.clear();
    for (auto &m : modules_)
      m.speed = 0.0;
    targets_ = modules_;
    impulse_flash_ = 0.75;

    const bool periodic = ref_traj_.is_closed && loop_mode_;
    const auto proj = projectOnto(pose_.x, pose_.y, ref_traj_, s_hint_, false, periodic);
    s_hint_ = proj.point.s;
    cur_proj_x_ = proj.point.x;
    cur_proj_y_ = proj.point.y;
    cur_ey_ = proj.ey;

    const bool was_finished = finished_;
    finished_ = false;

    const auto stamp = now();
    if (was_finished)
    {
      sendPath();
      reset_hold_ticks_ = 2;
    }
    else if (!paused_)
    {
      sendOdom(stamp);
    }
    sendTf(stamp);
    sendModules(stamp);
    sendJointStates(stamp);
    sendMarkers(stamp);
    sendStatus();
    RCLCPP_INFO(
        get_logger(), "Teleported robot via /initialpose to (%.2f, %.2f, %.1f deg)",
        pose_.x, pose_.y, pose_.theta * 180.0 / 3.14159265358979323846);
  }

  void SwerveSim::onClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr &message)
  {
    custom_waypoints_.push_back(Waypoint2D{message->point.x, message->point.y});
    sendMarkers(now());
    sendStatus();
    RCLCPP_INFO(
        get_logger(), "Added custom waypoint #%zu at (%.2f, %.2f)",
        custom_waypoints_.size(), message->point.x, message->point.y);
  }

} // namespace swerve_lqr
