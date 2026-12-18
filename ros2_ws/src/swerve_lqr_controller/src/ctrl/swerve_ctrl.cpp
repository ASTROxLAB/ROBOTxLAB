#include "swerve_ctrl.hpp"

#include <chrono>
#include <exception>
#include <memory>

namespace swerve_lqr
{

  SwerveCtrl::SwerveCtrl()
      : Node("swerve_lqr_controller")
  {
    loadParams();
    controller_.setParams(params_);

    const auto &dare_xy = controller_.dareGainXY();
    const auto &dare_yaw = controller_.dareGainYaw();
    RCLCPP_INFO(
        get_logger(),
        "Swerve LQR Controller initialized @ %.1f Hz | K_xy=[%.2f, %.2f] (zeta=%.2f, iters=%d) | "
        "K_yaw=[%.2f, %.2f] | FF=%s | ZeroOvershoot=%s",
        rate_hz_, dare_xy.kp, dare_xy.kv, dare_xy.zeta, dare_xy.iterations,
        dare_yaw.kp, dare_yaw.kv,
        params_.feedforward ? "ON" : "OFF",
        params_.no_overshoot ? "ON" : "OFF");

    // Transient-local QoS so latched reference paths are received even if published before startup
    auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "reference_path", path_qos,
        [this](const nav_msgs::msg::Path::SharedPtr message)
        { onPathMsg(message); });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::QoS(20),
        [this](const nav_msgs::msg::Odometry::SharedPtr message)
        { onOdomMsg(message); });

    module_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "module_states", rclcpp::QoS(20),
        [this](const sensor_msgs::msg::JointState::SharedPtr message)
        { onModuleMsg(message); });

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    module_pub_ = create_publisher<sensor_msgs::msg::JointState>("swerve_module_commands", 10);
    steer_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("steering_commands", 10);
    drive_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("drive_commands", 10);
    predict_pub_ = create_publisher<nav_msgs::msg::Path>("predicted_path", 10);
    metrics_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("tracking_metrics", 10);

    param_cb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &updates)
        { return onParamsSet(updates); });

    const auto period = std::chrono::duration<double>(params_.dt);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]()
        { onCtrlTick(); });
  }

} // namespace swerve_lqr

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try
  {
    rclcpp::spin(std::make_shared<swerve_lqr::SwerveCtrl>());
  }
  catch (const std::exception &error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("swerve_lqr_controller"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
