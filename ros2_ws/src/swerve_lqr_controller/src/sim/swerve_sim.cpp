#include "swerve_sim.hpp"

// ============================================================================
// Module: sim/swerve_sim.cpp
// Purpose: SwerveSim node initialization, ROS 2 topic/service wiring,
//          trajectory construction/reset, and executable entry point main().
//
// Companion Modules in src/sim/:
//   - sim_params.cpp          : Parameter validation & dynamic reconfiguration
//   - sim_services.cpp        : Pause/Step/Reset/Perturb/Waypoints/Pose services
//   - sim_command.cpp         : Incoming module/twist commands & 50 Hz stepping
//   - sim_metrics.cpp         : Tracking RMSE, overshoot, lap & phase metrics
//   - sim_outputs.cpp         : Odometry, TF, JointState & /sim_status outputs
//   - sim_markers_track.cpp   : RViz2 trajectory, trail, beacon & waypoint markers
//   - sim_markers_chassis.cpp : RViz2 wheel vectors, ey error & ICR markers
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "swerve_lqr_controller/track_preset.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr
{

  SwerveSim::SwerveSim()
      : Node("swerve_sim_node")
  {
    host_info_ = detectHostDevice();

    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    sim_rate_hz_ = declare_parameter<double>("sim_rate_hz", 50.0, fixed);

    SwerveParams swerve;
    swerve.wheelbase = declare_parameter<double>("wheelbase", 0.6, fixed);
    swerve.trackwidth = declare_parameter<double>("trackwidth", 0.6, fixed);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.08, fixed);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom", fixed);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link", fixed);
    auto_exit_ = declare_parameter<bool>("exit_on_goal", false, fixed);
    paused_ = declare_parameter<bool>("start_paused", false, fixed);

    swerve.slew_rate = declare_parameter<double>("module_slew_rate", 14.0);
    swerve.accel_limit = declare_parameter<double>("module_accel_lim", 9.0);

    preset_ = declare_parameter<std::string>("preset", "scurve");
    run_mode_ = declare_parameter<std::string>("run_mode", "single");
    const std::string heading_str = declare_parameter<std::string>("heading_mode", "tangent");

    profiler_.v_max = declare_parameter<double>("v_max", 2.4);
    profiler_.a_acc = declare_parameter<double>("a_acc", 1.5);
    profiler_.a_dec = declare_parameter<double>("a_dec", 1.8);
    profiler_.a_lat = declare_parameter<double>("a_lat", 1.6);
    profiler_.profile = declare_parameter<std::string>("profile", "scurve");

    drive_gain_ = declare_parameter<double>("drive_gain", 1.0);
    odom_pos_noise_std_ = declare_parameter<double>("odom_pos_noise_std", 0.0);
    odom_vel_noise_std_ = declare_parameter<double>("odom_vel_noise_std", 0.0);
    odom_yaw_noise_std_ = declare_parameter<double>("odom_yaw_noise_std", 0.0);
    cmd_latency_ticks_ = static_cast<int>(declare_parameter<int>("cmd_latency_ticks", 0));
    perturb_lat_m_ = declare_parameter<double>("perturb_lat_m", 0.45);
    perturb_yaw_deg_ = declare_parameter<double>("perturb_yaw_deg", 25.0);
    manual_override_ = declare_parameter<bool>("manual_override", false);
    device_profile_str_ = declare_parameter<std::string>("device_profile", "auto");
    marker_stride_ = static_cast<int>(declare_parameter<int>("marker_stride", 2));

    requirePos("sim_rate_hz", sim_rate_hz_);
    requirePos("wheelbase", swerve.wheelbase);
    requirePos("trackwidth", swerve.trackwidth);
    requirePos("wheel_radius", wheel_radius_);
    requirePos("module_slew_rate", swerve.slew_rate);
    requirePos("module_accel_lim", swerve.accel_limit);
    requirePos("v_max", profiler_.v_max);
    requirePos("a_acc", profiler_.a_acc);
    requirePos("a_dec", profiler_.a_dec);
    requirePos("a_lat", profiler_.a_lat);
    requirePos("drive_gain", drive_gain_);

    if (odom_pos_noise_std_ < 0.0 || odom_vel_noise_std_ < 0.0 || odom_yaw_noise_std_ < 0.0)
    {
      throw std::invalid_argument("odom noise standard deviations must be >= 0.0");
    }
    cmd_latency_ticks_ = std::clamp(cmd_latency_ticks_, 0, 12);
    marker_stride_ = std::clamp(marker_stride_, 1, 20);
    active_device_ = parseDeviceKind(device_profile_str_);

    sim_dt_ = 1.0 / sim_rate_hz_;
    kinematics_.setParams(swerve);

    requireOneOf("preset", preset_, {"scurve", "corner90", "slalom", "sprint", "circuit", "figure8"});
    requireOneOf("run_mode", run_mode_, {"single", "loop"});
    requireOneOf("heading_mode", heading_str, {"tangent", "crab", "spin"});
    requireOneOf("profile", profiler_.profile, {"scurve", "trap"});
    requireOneOf("device_profile", device_profile_str_, {"auto", "desktop", "intel_nuc", "raspberry_pi", "jetson"});
    yaw_mode_ = parseHeading(heading_str);
    loop_mode_ = (run_mode_ == "loop");

    latest_health_ = health_sampler_.sample(active_device_);
    last_health_at_ = std::chrono::steady_clock::now();

    rebuildTrajectory();
    placeAtStart();

    auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("reference_path", path_qos);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    module_pub_ = create_publisher<sensor_msgs::msg::JointState>("module_states", 20);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);
    status_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("sim_status", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("swerve_markers", 10);
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    module_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "swerve_module_commands", rclcpp::QoS(20),
        [this](const sensor_msgs::msg::JointState::SharedPtr m) { onModuleCmd(m); });
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(20),
        [this](const geometry_msgs::msg::Twist::SharedPtr m) { onCmdVel(m); });
    manual_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "swerve_sim/manual_cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr m) { onManualCmdVel(m); });
    init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", rclcpp::QoS(5),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) { onInitialPose(m); });
    clicked_pt_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "clicked_point", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::PointStamped::SharedPtr m) { onClickedPoint(m); });

    using SetBoolReq = std_srvs::srv::SetBool::Request::SharedPtr;
    using SetBoolRes = std_srvs::srv::SetBool::Response::SharedPtr;
    using TriggerReq = std_srvs::srv::Trigger::Request::SharedPtr;
    using TriggerRes = std_srvs::srv::Trigger::Response::SharedPtr;

    pause_srv_ = create_service<std_srvs::srv::SetBool>(
        "swerve_sim/set_paused",
        [this](const SetBoolReq req, SetBoolRes res) { onSetPaused(req, res); });
    step_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/step",
        [this](const TriggerReq req, TriggerRes res) { onStepSrv(req, res); });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/reset",
        [this](const TriggerReq req, TriggerRes res) { onResetSrv(req, res); });
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/stop",
        [this](const TriggerReq req, TriggerRes res) { onStopSrv(req, res); });
    shutdown_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/shutdown",
        [this](const TriggerReq req, TriggerRes res) { onShutdownSrv(req, res); });
    perturb_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/perturb",
        [this](const TriggerReq req, TriggerRes res) { onPerturbSrv(req, res); });
    clear_trail_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/clear_trail",
        [this](const TriggerReq req, TriggerRes res) { onClearTrailSrv(req, res); });
    pop_wp_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/pop_waypoint",
        [this](const TriggerReq req, TriggerRes res) { onPopWaypointSrv(req, res); });
    clear_wp_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/clear_waypoints",
        [this](const TriggerReq req, TriggerRes res) { onClearWaypointsSrv(req, res); });
    apply_wp_srv_ = create_service<std_srvs::srv::Trigger>(
        "swerve_sim/apply_waypoints",
        [this](const TriggerReq req, TriggerRes res) { onApplyWaypointsSrv(req, res); });
    xlock_srv_ = create_service<std_srvs::srv::SetBool>(
        "swerve_sim/x_lock",
        [this](const SetBoolReq req, SetBoolRes res) { onXLockSrv(req, res); });

    param_cb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &updates) { return onParamsSet(updates); });

    const auto stamp = now();
    sendPath();
    if (!paused_) sendOdom(stamp);
    else sendTf(stamp);
    sendModules(stamp);
    sendJointStates(stamp);
    sendMarkers(stamp);
    sendStatus();

    RCLCPP_INFO(
        get_logger(),
        "Swerve Sim Node started @ %.1f Hz | preset='%s' (%zu pts, %.2f m, closed=%s) | mode=%s | host=%s (%s)",
        sim_rate_hz_, preset_.c_str(), ref_traj_.points.size(), ref_traj_.total_s,
        ref_traj_.is_closed ? "true" : "false", run_mode_.c_str(),
        deviceProfileSpec(active_device_).short_tag, host_info_.arch.c_str());

    const auto period = std::chrono::duration<double>(sim_dt_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { onSimTimer(); });
  }

  void SwerveSim::rebuildTrajectory()
  {
    profiler_.stop_at_goal = !loop_mode_;
    if (preset_ == "custom" && active_custom_waypoints_.size() >= 2)
    {
      ref_traj_ = buildTraj(active_custom_waypoints_, profiler_, active_custom_closed_, 30);
    }
    else
    {
      const auto preset_track = presetTrack(preset_);
      ref_traj_ = buildTraj(preset_track.waypoints, profiler_, preset_track.is_closed, 30);
    }
    if (!ref_traj_.points.empty())
    {
      cur_v_ref_ = ref_traj_.points.front().v_ref;
      const auto &goal = ref_traj_.points.back();
      cur_dist_goal_ = std::hypot(goal.x - pose_.x, goal.y - pose_.y);
    }
  }

  void SwerveSim::placeAtStart()
  {
    const auto &p0 = ref_traj_.points.front();
    const bool periodic = ref_traj_.is_closed && loop_mode_;
    const auto h0 = headingRef(p0, ref_traj_.total_s, yaw_mode_, 4.0, 8.0, periodic);
    pose_ = ChassisPose{p0.x, p0.y, h0.theta};
    cur_proj_x_ = p0.x;
    cur_proj_y_ = p0.y;
    vx_world_ = 0.0;
    vy_world_ = 0.0;
    omega_ = 0.0;
    a_long_ = 0.0;
    steer_vel_.fill(0.0);
    cmd_delay_queue_.clear();
    if (loop_mode_)
    {
      vx_world_ = p0.v_ref * std::cos(p0.yaw);
      vy_world_ = p0.v_ref * std::sin(p0.yaw);
      omega_ = h0.omega_ref;
      kinematics_.syncModules(pose_.theta, vx_world_, vy_world_, omega_, modules_);
      targets_ = modules_;
    }
    else
    {
      modules_ = {};
      targets_ = {};
    }
    s_hint_ = 0.0;
    cur_ey_ = 0.0;
    cur_e_theta_ = 0.0;
    cur_omega_ref_ = h0.omega_ref;
    cur_v_ref_ = p0.v_ref;
    const auto &goal = ref_traj_.points.back();
    cur_dist_goal_ = std::hypot(goal.x - pose_.x, goal.y - pose_.y);
    phase_code_ = paused_ ? 5 : 0;
  }

  void SwerveSim::resetRun(bool publish_path)
  {
    x_locked_ = false;
    step_permit_ = 0;
    rebuildTrajectory();
    placeAtStart();

    sim_time_ = 0.0;
    finished_ = false;
    samples_ = 0;
    sum_ey_sq_ = 0.0;
    peak_ey_ = 0.0;
    overshoot_ = 0.0;
    exit_ticks_ = 0;
    laps_ = 0;
    lap_start_ = 0.0;
    lap_samples_ = 0;
    lap_ey_sq_ = 0.0;
    lap_peak_ey_ = 0.0;
    impulse_flash_ = 0.0;
    wheel_spin_.fill(0.0);
    trail_.clear();
    trail_.push_back(Waypoint2D{pose_.x, pose_.y});

    const auto stamp = now();
    if (publish_path) sendPath();
    sendTf(stamp);
    sendModules(stamp);
    sendJointStates(stamp);
    sendMarkers(stamp);
    sendStatus();

    reset_hold_ticks_ = 2;
    mod_cmd_at_ = std::chrono::steady_clock::now();
  }

} // namespace swerve_lqr

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try
  {
    rclcpp::spin(std::make_shared<swerve_lqr::SwerveSim>());
  }
  catch (const std::exception &error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("swerve_sim_node"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
