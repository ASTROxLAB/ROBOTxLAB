#include "swerve_sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace swerve_lqr
{

  void SwerveSim::sendPath()
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now();
    path_msg.header.frame_id = odom_frame_;
    path_msg.poses.reserve(ref_traj_.points.size());

    for (const auto &point : ref_traj_.points)
    {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header = path_msg.header;
      stamped.pose.position.x = point.x;
      stamped.pose.position.y = point.y;
      tf2::Quaternion quat;
      quat.setRPY(0.0, 0.0, point.yaw);
      stamped.pose.orientation.x = quat.x();
      stamped.pose.orientation.y = quat.y();
      stamped.pose.orientation.z = quat.z();
      stamped.pose.orientation.w = quat.w();
      path_msg.poses.push_back(stamped);
    }
    path_pub_->publish(path_msg);
  }

  void SwerveSim::sendTf(const rclcpp::Time &stamp)
  {
    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, pose_.theta);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = pose_.x;
    tf_msg.transform.translation.y = pose_.y;
    tf_msg.transform.rotation.x = quat.x();
    tf_msg.transform.rotation.y = quat.y();
    tf_msg.transform.rotation.z = quat.z();
    tf_msg.transform.rotation.w = quat.w();
    tf_pub_->sendTransform(tf_msg);
  }

  void SwerveSim::sendOdom(const rclcpp::Time &stamp)
  {
    double meas_x = pose_.x;
    double meas_y = pose_.y;
    double meas_theta = pose_.theta;

    const double c_true = std::cos(pose_.theta);
    const double s_true = std::sin(pose_.theta);
    double meas_vbx = vx_world_ * c_true + vy_world_ * s_true;
    double meas_vby = -vx_world_ * s_true + vy_world_ * c_true;
    double meas_omega = omega_;

    // Optional Gaussian sensor noise injection for HIL testing (exact zero when std == 0.0)
    if (odom_pos_noise_std_ > 0.0)
    {
      std::normal_distribution<double> dist_xy(0.0, odom_pos_noise_std_);
      meas_x += dist_xy(rng_);
      meas_y += dist_xy(rng_);
    }
    if (odom_yaw_noise_std_ > 0.0)
    {
      std::normal_distribution<double> dist_th(0.0, odom_yaw_noise_std_);
      meas_theta += dist_th(rng_);
      meas_omega += dist_th(rng_) * 2.0;
    }
    if (odom_vel_noise_std_ > 0.0)
    {
      std::normal_distribution<double> dist_v(0.0, odom_vel_noise_std_);
      meas_vbx += dist_v(rng_);
      meas_vby += dist_v(rng_);
    }

    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, meas_theta);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = meas_x;
    odom.pose.pose.position.y = meas_y;
    odom.pose.pose.orientation.x = quat.x();
    odom.pose.pose.orientation.y = quat.y();
    odom.pose.pose.orientation.z = quat.z();
    odom.pose.pose.orientation.w = quat.w();

    odom.twist.twist.linear.x = meas_vbx;
    odom.twist.twist.linear.y = meas_vby;
    odom.twist.twist.angular.z = meas_omega;
    odom_pub_->publish(odom);

    // Broadcast ground-truth robot pose to TF for RViz2 visualization
    sendTf(stamp);
  }

  void SwerveSim::sendModules(const rclcpp::Time &stamp)
  {
    sensor_msgs::msg::JointState js_msg;
    js_msg.header.stamp = stamp;
    js_msg.name = {"fl_steer", "fr_steer", "bl_steer", "br_steer"};
    js_msg.position = {modules_[0].angle, modules_[1].angle, modules_[2].angle, modules_[3].angle};
    js_msg.velocity = {modules_[0].speed, modules_[1].speed, modules_[2].speed, modules_[3].speed};
    module_pub_->publish(js_msg);
  }

  void SwerveSim::sendJointStates(const rclcpp::Time &stamp)
  {
    sensor_msgs::msg::JointState js_msg;
    js_msg.header.stamp = stamp;
    js_msg.name = {
        "fl_steer", "fr_steer", "bl_steer", "br_steer",
        "fl_wheel", "fr_wheel", "bl_wheel", "br_wheel"};
    js_msg.position = {
        modules_[0].angle, modules_[1].angle, modules_[2].angle, modules_[3].angle,
        wheel_spin_[0], wheel_spin_[1], wheel_spin_[2], wheel_spin_[3]};
    js_msg.velocity = {
        steer_vel_[0], steer_vel_[1], steer_vel_[2], steer_vel_[3],
        modules_[0].speed / wheel_radius_,
        modules_[1].speed / wheel_radius_,
        modules_[2].speed / wheel_radius_,
        modules_[3].speed / wheel_radius_};
    joint_pub_->publish(js_msg);
  }

  // Publishes live telemetry for the RViz2 Control Panel:
  // [0..15] Core trajectory & tracking KPIs (backward compatible)
  // [16] pose_x, [17] pose_y, [18] pose_theta, [19] body_vx, [20] body_vy, [21] omega,
  // [22] e_theta, [23] omega_ref, [24] x_locked, [25] manual_override,
  // [26] host_cpu_pct, [27] host_temp_c, [28] host_ram_used_mb, [29] host_ram_total_mb,
  // [30] sim_step_us, [31] active_device_kind
  void SwerveSim::sendStatus()
  {
    const double rmse =
        (samples_ > 0)
            ? std::sqrt(sum_ey_sq_ / static_cast<double>(samples_))
            : 0.0;
    const double c = std::cos(pose_.theta);
    const double s = std::sin(pose_.theta);
    const double vbx = vx_world_ * c + vy_world_ * s;
    const double vby = -vx_world_ * s + vy_world_ * c;

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
        sim_time_,
        std::max(0.01, ref_traj_.total_s),
        s_hint_,
        std::hypot(vx_world_, vy_world_),
        a_long_,
        cur_ey_,
        rmse,
        peak_ey_,
        overshoot_,
        cur_dist_goal_,
        cur_v_ref_,
        finished_ ? 1.0 : 0.0,
        paused_ ? 1.0 : 0.0,
        static_cast<double>(laps_),
        static_cast<double>(phase_code_),
        static_cast<double>(custom_waypoints_.size()),
        pose_.x,
        pose_.y,
        pose_.theta,
        vbx,
        vby,
        omega_,
        cur_e_theta_,
        cur_omega_ref_,
        x_locked_ ? 1.0 : 0.0,
        manual_override_ ? 1.0 : 0.0,
        latest_health_.cpu_usage_pct,
        latest_health_.cpu_temp_c,
        latest_health_.ram_used_mb,
        latest_health_.ram_total_mb,
        last_step_us_,
        static_cast<double>(static_cast<int>(active_device_))};
    status_pub_->publish(msg);
  }

} // namespace swerve_lqr
