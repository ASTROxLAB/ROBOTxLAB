#include "swerve_ctrl.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>

#include <geometry_msgs/msg/pose_stamped.hpp>

namespace swerve_lqr
{

  void SwerveCtrl::onCtrlTick()
  {
    if (!has_odom_ || !controller_.trajLoaded())
    {
      return;
    }
    // Start only once a command topic has a subscriber. Commands published before that are
    // dropped, and computing anyway would advance the controller's state (jerk limiter,
    // projection hint) while the robot stands still, e.g. when odometry comes from another
    // node and the base driver starts late.
    if (!has_cmd_sub_)
    {
      has_cmd_sub_ = cmd_vel_pub_->get_subscription_count() > 0 ||
                     module_pub_->get_subscription_count() > 0 ||
                     steer_pub_->get_subscription_count() > 0 ||
                     drive_pub_->get_subscription_count() > 0;
      if (!has_cmd_sub_)
      {
        RCLCPP_INFO_ONCE(
            get_logger(),
            "Waiting for a subscriber to cmd_vel, swerve_module_commands, steering_commands or "
            "drive_commands");
        return;
      }
    }
    // Compute at most once per odometry sample. The velocity command is rebuilt from the
    // measured velocity (v_cmd = v_measured + a*dt), so a second tick on the same sample would
    // lose a tick of acceleration. And if odometry stops, the controller stops commanding
    // instead of driving on a frozen state; the base's command timeout then stops the robot.
    if (!odom_fresh_)
    {
      const double odom_age =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - last_odom_).count();
      if (odom_age > 0.5)
      {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No new odometry for %.1f s: not sending commands", odom_age);
      }
      return;
    }
    odom_fresh_ = false;

    const auto t0 = std::chrono::steady_clock::now();
    const LqrOutput output = controller_.computeCmd(robot_state_, cur_modules_);
    const double exec_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    if (!has_modules_)
    {
      cur_modules_ = output.module_cmds;
    }

    sendCommands(output);
    sendMetrics(output, exec_us);

    // Publish the LQR predicted horizon path at ~10 Hz (every 5th control tick)
    if ((tick_count_++ % 5) == 0)
    {
      sendPredPath();
    }

    if (output.finished && !goal_logged_)
    {
      goal_logged_ = true;
      RCLCPP_INFO(
          get_logger(),
          "Goal reached! Final distance error = %.1f mm",
          output.dist_goal * 1000.0);
    }
  }

  void SwerveCtrl::sendCommands(const LqrOutput &output)
  {
    // Chassis body Twist (cmd_vel)
    geometry_msgs::msg::Twist twist_msg;
    twist_msg.linear.x = output.cmd_body.vx;
    twist_msg.linear.y = output.cmd_body.vy;
    twist_msg.angular.z = output.cmd_body.omega;
    cmd_vel_pub_->publish(twist_msg);

    // 4-wheel module commands (JointState + Float64MultiArrays)
    sensor_msgs::msg::JointState js_msg;
    js_msg.header.stamp = now();
    js_msg.name = {"fl_steer", "fr_steer", "bl_steer", "br_steer"};
    js_msg.position.resize(4);
    js_msg.velocity.resize(4);

    std_msgs::msg::Float64MultiArray steer_msg;
    std_msgs::msg::Float64MultiArray drive_msg;
    steer_msg.data.resize(4);
    drive_msg.data.resize(4);

    for (std::size_t i = 0; i < 4; ++i)
    {
      js_msg.position[i] = output.module_cmds[i].angle;
      js_msg.velocity[i] = output.module_cmds[i].speed;
      steer_msg.data[i] = output.module_cmds[i].angle;
      drive_msg.data[i] = output.module_cmds[i].speed;
    }
    module_pub_->publish(js_msg);
    steer_pub_->publish(steer_msg);
    drive_pub_->publish(drive_msg);
  }

  // Publishes [ey, s_proj, dist_goal, v_ref, speed, kp_xy, kv_xy, zeta_xy,
  //            e_theta, omega, omega_ref, exec_us, rate_hz] on tracking_metrics.
  void SwerveCtrl::sendMetrics(const LqrOutput &output, double exec_us)
  {
    std_msgs::msg::Float64MultiArray metrics_msg;
    metrics_msg.data = {
        output.ey,
        output.s_proj,
        output.dist_goal,
        output.v_ref,
        std::hypot(robot_state_.vx, robot_state_.vy),
        controller_.dareGainXY().kp,
        controller_.dareGainXY().kv,
        controller_.dareGainXY().zeta,
        output.e_theta,
        robot_state_.omega,
        output.omega_ref,
        exec_us,
        rate_hz_};
    metrics_pub_->publish(metrics_msg);
  }

  // Publishes the path the LQR predicts over the next horizon_s_ seconds.
  void SwerveCtrl::sendPredPath()
  {
    const auto rollout = controller_.predictPath(robot_state_, horizon_s_);
    nav_msgs::msg::Path pred_msg;
    pred_msg.header.stamp = now();
    pred_msg.header.frame_id = odom_frame_;
    pred_msg.poses.reserve(rollout.size());
    for (const auto &point : rollout)
    {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header = pred_msg.header;
      stamped.pose.position.x = point.x;
      stamped.pose.position.y = point.y;
      stamped.pose.orientation.w = 1.0;
      pred_msg.poses.push_back(stamped);
    }
    predict_pub_->publish(pred_msg);
  }

} // namespace swerve_lqr
