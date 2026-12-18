#include "swerve_ctrl.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>

#if __has_include(<tf2/LinearMath/Matrix3x3.hpp>)
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#endif

#include "swerve_lqr_controller/se2_lie_ops.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr
{

  void SwerveCtrl::onPathMsg(const nav_msgs::msg::Path::SharedPtr &message)
  {
    if (message->poses.size() < 2)
    {
      RCLCPP_WARN(get_logger(), "Received reference_path with < 2 poses; ignoring.");
      return;
    }

    path_points_.clear();
    path_points_.reserve(message->poses.size());
    for (const auto &stamped : message->poses)
    {
      path_points_.push_back(Waypoint2D{stamped.pose.position.x, stamped.pose.position.y});
    }

    // Auto-detect closed loop when endpoints coincide
    const auto &first = path_points_.front();
    const auto &last = path_points_.back();
    path_closed_ = (path_points_.size() >= 4) &&
                   (std::hypot(first.x - last.x, first.y - last.y) < 0.10);

    const Trajectory traj = trajFromPath(path_points_, params_.profiler, path_closed_);
    controller_.loadTraj(traj);
    goal_logged_ = false;

    RCLCPP_INFO(
        get_logger(),
        "Loaded reference_path: %zu poses -> %zu profiled samples, length=%.2f m, closed=%s",
        message->poses.size(), traj.points.size(), traj.total_s,
        path_closed_ ? "true" : "false");
    warnOpenLoop();
  }

  void SwerveCtrl::warnOpenLoop() const
  {
    if (!params_.loop_mode || path_closed_ || path_points_.size() < 2)
    {
      return;
    }
    const auto &first = path_points_.front();
    const auto &last = path_points_.back();
    RCLCPP_WARN(
        get_logger(),
        "run_mode 'loop' on an open reference_path (its ends are %.2f m apart): the controller "
        "will not stop at the end of the path. Loop mode is meant for closed paths; "
        "swerve_sim_node restarts the robot at the start of open tracks.",
        std::hypot(last.x - first.x, last.y - first.y));
  }

  void SwerveCtrl::onOdomMsg(const nav_msgs::msg::Odometry::SharedPtr &message)
  {
    const auto &quat = message->pose.pose.orientation;
    tf2::Quaternion tf_q(quat.x, quat.y, quat.z, quat.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);

    // ROS nav_msgs/Odometry twist is in child_frame_id (body frame); rotate to world frame
    const double vbx = message->twist.twist.linear.x;
    const double vby = message->twist.twist.linear.y;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    robot_state_.x = message->pose.pose.position.x;
    robot_state_.y = message->pose.pose.position.y;
    robot_state_.theta = yaw;
    robot_state_.vx = vbx * c - vby * s;
    robot_state_.vy = vbx * s + vby * c;
    robot_state_.omega = message->twist.twist.angular.z;
    has_odom_ = true;
    odom_fresh_ = true;
    last_odom_ = std::chrono::steady_clock::now();
  }

  void SwerveCtrl::onModuleMsg(const sensor_msgs::msg::JointState::SharedPtr &message)
  {
    static constexpr std::array<const char *, 4> kNames = {
        "fl_steer", "fr_steer", "bl_steer", "br_steer"};
    for (std::size_t joint = 0; joint < message->name.size(); ++joint)
    {
      for (std::size_t wheel = 0; wheel < 4; ++wheel)
      {
        if (message->name[joint] == kNames[wheel])
        {
          if (joint < message->position.size())
          {
            cur_modules_[wheel].angle = wrapAngle(message->position[joint]);
          }
          if (joint < message->velocity.size())
          {
            cur_modules_[wheel].speed = message->velocity[joint];
          }
        }
      }
    }
    has_modules_ = true;
  }

} // namespace swerve_lqr
