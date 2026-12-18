#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  // ROS 2 node around LqrTracker: follows reference_path using odom (and module_states when
  // available), and publishes cmd_vel, the module commands, the predicted path and metrics.
  class SwerveCtrl : public rclcpp::Node
  {
  public:
    SwerveCtrl();

  private:
    // ctrl_params.cpp: declaration, validation and runtime updates of the parameters
    void loadParams();
    static std::string checkParam(const rclcpp::Parameter &param);
    static void requireValid(const rclcpp::Parameter &param);
    rcl_interfaces::msg::SetParametersResult onParamsSet(
        const std::vector<rclcpp::Parameter> &updates);

    // ctrl_apply.cpp
    bool applyParam(const rclcpp::Parameter &param, LqrParams &config);

    // ctrl_inputs.cpp: subscription callbacks
    void onPathMsg(const nav_msgs::msg::Path::SharedPtr &message);
    void warnOpenLoop() const;
    void onOdomMsg(const nav_msgs::msg::Odometry::SharedPtr &message);
    void onModuleMsg(const sensor_msgs::msg::JointState::SharedPtr &message);

    // ctrl_output.cpp: the control tick and what it publishes
    void onCtrlTick();
    void sendCommands(const LqrOutput &output);
    void sendMetrics(const LqrOutput &output, double exec_us);
    void sendPredPath();

    double rate_hz_{50.0};
    double horizon_s_{1.6};
    std::string odom_frame_{"odom"};

    LqrParams params_;
    LqrTracker controller_;

    RobotState2D robot_state_;
    std::array<ModuleState, 4> cur_modules_{};
    std::vector<Waypoint2D> path_points_;
    bool path_closed_{false};
    bool has_odom_{false};
    bool odom_fresh_{false};
    std::chrono::steady_clock::time_point last_odom_{};
    bool has_cmd_sub_{false};
    bool has_modules_{false};
    bool goal_logged_{false};
    std::size_t tick_count_{0};

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr module_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr module_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steer_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr drive_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predict_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  };

} // namespace swerve_lqr
