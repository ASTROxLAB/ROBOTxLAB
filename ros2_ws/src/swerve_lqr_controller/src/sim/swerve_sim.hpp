#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <deque>
#include <initializer_list>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "swerve_lqr_controller/device_profile.hpp"
#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr
{

  // Simulated 4WIS/4WID swerve base: steps module dynamics on each command, follows preset or
  // custom tracks, supports single-step debugging, HIL plant imperfections (drive gain, command
  // latency, Gaussian odom noise), 45-deg X-Lock defense brake, manual holonomic teleop override,
  // ICR & cross-track RViz markers, and onboard edge-device health telemetry.
  class SwerveSim : public rclcpp::Node
  {
  public:
    SwerveSim();

  private:
    // swerve_sim.cpp & sim_params.cpp: construction, dynamic parameters, trajectory rebuild
    static void requireOneOf(
        const std::string &name, const std::string &value,
        std::initializer_list<const char *> allowed);
    static void requirePos(const std::string &name, double value);
    void rebuildTrajectory();
    void placeAtStart();
    void resetRun(bool publish_path = true);
    rcl_interfaces::msg::SetParametersResult onParamsSet(
        const std::vector<rclcpp::Parameter> &updates);

    // sim_services.cpp: interactive ROS 2 service and pose/waypoint/teleop callbacks

    void onSetPaused(
        const std_srvs::srv::SetBool::Request::SharedPtr &req,
        std_srvs::srv::SetBool::Response::SharedPtr &res);
    void onStepSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onResetSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onStopSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onShutdownSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onPerturbSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onClearTrailSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onPopWaypointSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onClearWaypointsSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onApplyWaypointsSrv(
        const std_srvs::srv::Trigger::Request::SharedPtr &req,
        std_srvs::srv::Trigger::Response::SharedPtr &res);
    void onXLockSrv(
        const std_srvs::srv::SetBool::Request::SharedPtr &req,
        std_srvs::srv::SetBool::Response::SharedPtr &res);
    void onInitialPose(
        const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr &message);
    void onClickedPoint(
        const geometry_msgs::msg::PointStamped::SharedPtr &message);
    void onManualCmdVel(
        const geometry_msgs::msg::Twist::SharedPtr &message);

    // sim_command.cpp: incoming commands and plant stepping
    void onModuleCmd(const sensor_msgs::msg::JointState::SharedPtr &message);
    void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr &message);
    void onSimTimer();
    void stepAndSend(bool step, bool publish_odom = true);

    // sim_metrics.cpp: tracking statistics and the run and lap summaries
    void updateStats();
    void updateLaps(double ey, bool crossed_seam, double s_rem);
    int classifyPhase(double curvature, double s_rem) const;

    // sim_outputs.cpp, sim_markers_track.cpp, and sim_markers_chassis.cpp: simulator outputs
    void sendPath();
    void sendTf(const rclcpp::Time &stamp);
    void sendOdom(const rclcpp::Time &stamp);
    void sendModules(const rclcpp::Time &stamp);
    void sendJointStates(const rclcpp::Time &stamp);
    void sendStatus();
    void appendTrackMarkers(
        const rclcpp::Time &stamp,
        visualization_msgs::msg::MarkerArray &marker_msg) const;
    void appendChassisMarkers(
        const rclcpp::Time &stamp,
        visualization_msgs::msg::MarkerArray &marker_msg) const;
    void sendMarkers(const rclcpp::Time &stamp);

    double sim_rate_hz_{50.0};
    double sim_dt_{0.02};
    double sim_time_{0.0};
    double wheel_radius_{0.08};
    std::string preset_{"scurve"};
    std::string run_mode_{"single"};
    bool loop_mode_{false};
    HeadingMode yaw_mode_{HeadingMode::Tangent};
    std::string odom_frame_{"odom"};
    std::string base_frame_{"base_link"};
    bool auto_exit_{false};
    bool paused_{false};
    int reset_hold_ticks_{0};
    int step_permit_{0};
    std::chrono::steady_clock::time_point step_req_at_{};

    // HIL realism & disturbance parameters (defaults preserve exact browser parity)
    double drive_gain_{1.0};
    double odom_pos_noise_std_{0.0};
    double odom_vel_noise_std_{0.0};
    double odom_yaw_noise_std_{0.0};
    int cmd_latency_ticks_{0};
    double perturb_lat_m_{0.45};
    double perturb_yaw_deg_{25.0};
    bool manual_override_{false};
    bool x_locked_{false};
    int marker_stride_{2};

    // Device & host health diagnostics
    std::string device_profile_str_{"auto"};
    HostDeviceInfo host_info_{};
    DeviceKind active_device_{DeviceKind::Desktop};
    HostHealthSampler health_sampler_{};
    HostHealthSample latest_health_{};
    std::chrono::steady_clock::time_point last_health_at_{};
    double last_step_us_{0.0};

    std::mt19937 rng_{42u};
    std::deque<std::array<ModuleState, 4>> cmd_delay_queue_;
    ChassisTwist manual_twist_{};
    std::chrono::steady_clock::time_point manual_cmd_at_{};

    SpeedParams profiler_{};
    Kinematics kinematics_;
    Trajectory ref_traj_;

    ChassisPose pose_;
    double vx_world_{0.0};
    double vy_world_{0.0};
    double omega_{0.0};
    double a_long_{0.0};
    std::array<ModuleState, 4> modules_{};
    std::array<ModuleState, 4> targets_{};
    std::array<double, 4> wheel_spin_{};
    std::array<double, 4> steer_vel_{};

    bool has_mod_cmd_{false};
    bool has_cmd_vel_{false};
    std::chrono::steady_clock::time_point mod_cmd_at_{};
    std::chrono::steady_clock::time_point cmd_vel_t0_{};
    bool finished_{false};
    double s_hint_{0.0};
    double cur_proj_x_{0.0};
    double cur_proj_y_{0.0};
    double cur_ey_{0.0};
    double cur_e_theta_{0.0};
    double cur_omega_ref_{0.0};
    double cur_v_ref_{0.0};
    double cur_dist_goal_{0.0};
    int phase_code_{0};
    double impulse_flash_{0.0};
    std::size_t samples_{0};
    double sum_ey_sq_{0.0};
    double peak_ey_{0.0};
    double overshoot_{0.0};
    int exit_ticks_{0};
    int laps_{0};
    double lap_start_{0.0};
    std::size_t lap_samples_{0};
    double lap_ey_sq_{0.0};
    double lap_peak_ey_{0.0};
    std::size_t tick_count_{0};

    std::vector<Waypoint2D> trail_;
    std::vector<Waypoint2D> custom_waypoints_;
    std::vector<Waypoint2D> active_custom_waypoints_;
    bool active_custom_closed_{false};

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr module_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr status_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr module_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_pt_sub_;

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr step_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr perturb_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_trail_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pop_wp_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_wp_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr apply_wp_srv_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr xlock_srv_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr shutdown_timer_;
  };

} // namespace swerve_lqr
