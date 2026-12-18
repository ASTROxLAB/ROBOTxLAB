#pragma once

// ============================================================================
// Module: web_types.hpp
// Purpose: Thread-safe telemetry snapshots, mirrored ROS 2 parameter state,
//          and HTTP response structs shared between ROS 2 and HTTP threads.
// ============================================================================

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_value.hpp>

#include "swerve_lqr_controller/device_profile.hpp"

namespace swerve_lqr_web
{

  struct SimTelemetry
  {
    bool valid{false};
    double sim_time{0.0};
    double total_s{1.0};
    double s_proj{0.0};
    double speed{0.0};
    double a_long{0.0};
    double ey{0.0};
    double rmse{0.0};
    double peak_ey{0.0};
    double overshoot{0.0};
    double dist_goal{0.0};
    double v_ref{0.0};
    bool finished{false};
    bool paused{false};
    int laps{0};
    int phase_code{0};
    int custom_wp_count{0};
    double pose_x{0.0};
    double pose_y{0.0};
    double pose_theta{0.0};
    double body_vx{0.0};
    double body_vy{0.0};
    double omega{0.0};
    double e_theta{0.0};
    double omega_ref{0.0};
    bool x_locked{false};
    bool manual_override{false};
    double host_cpu_pct{0.0};
    double host_temp_c{-1.0};
    double host_ram_used_mb{0.0};
    double host_ram_total_mb{0.0};
    double sim_step_us{0.0};
    int active_device_kind{0};
    std::chrono::steady_clock::time_point stamp{};
  };

  struct CtrlTelemetry
  {
    bool alive{false};
    double ey{0.0};
    double s_proj{0.0};
    double dist_goal{0.0};
    double v_ref{0.0};
    double speed{0.0};
    double kp_xy{0.0};
    double kv_xy{0.0};
    double zeta_xy{0.0};
    double e_theta{0.0};
    double omega{0.0};
    double omega_ref{0.0};
    double exec_us{0.0};
    double rate_hz{50.0};
    std::chrono::steady_clock::time_point stamp{};
  };

  struct OdomSnapshot
  {
    bool valid{false};
    double x{0.0};
    double y{0.0};
    double theta{0.0};
    double vx{0.0};
    double vy{0.0};
    double omega{0.0};
    std::chrono::steady_clock::time_point stamp{};
  };

  struct ModuleSnapshot
  {
    std::array<double, 4> angle{};
    std::array<double, 4> speed{};
    bool valid{false};
  };

  struct ScenePt2
  {
    double x{0.0};
    double y{0.0};
  };

  struct SceneColoredPt
  {
    double x{0.0};
    double y{0.0};
    float r{0.22f};
    float g{0.74f};
    float b{0.97f};
  };

  struct SceneSnapshot
  {
    std::uint64_t scene_rev{1};
    bool ref_path_from_markers{false};
    std::vector<SceneColoredPt> ref_path;
    bool has_start{false};
    ScenePt2 start{};
    bool has_goal{false};
    ScenePt2 goal{};
    std::vector<ScenePt2> custom_waypoints;

    // Live dynamic overlays streamed at 25 Hz
    std::vector<ScenePt2> trail;
    std::vector<ScenePt2> pred_path;
    bool has_proj{false};
    double proj_x{0.0};
    double proj_y{0.0};
    double impulse_dia{0.0};
    double impulse_alpha{0.0};
  };

  struct ParamMirror
  {
    double control_rate_hz{50.0};
    double wheelbase{0.60};
    double trackwidth{0.60};
    double wheel_radius{0.08};

    // Motion profiler
    std::string profile{"scurve"};
    double v_max{2.4};
    double a_acc{1.5};
    double a_dec{1.8};
    double a_lat{1.6};
    double max_jerk{5.5};
    bool zero_overshoot{true};

    // Track & run mode
    std::string preset{"scurve"};
    std::string heading_mode{"tangent"};
    std::string run_mode{"single"};

    // LQR weights
    double q_pos{18.0};
    double q_vel{4.0};
    double r_acc{1.0};
    double q_yaw{12.0};
    double q_omega{2.6};
    double prediction_horizon_s{1.6};
    bool use_feedforward{true};

    // Swerve kinematics & module actuator limits
    bool azimuth_optimization{true};
    bool cosine_scaling{true};
    bool desaturate_and_discretize{true};
    double max_wheel_speed{4.2};
    double module_slew_rate{14.0};
    double module_accel_lim{9.0};
    bool manual_override{false};

    // Sim Lab HIL realism & disturbance
    double drive_gain{1.0};
    int cmd_latency_ticks{0};
    double odom_pos_noise_std{0.0};
    double odom_vel_noise_std{0.0};
    double odom_yaw_noise_std{0.0};
    double perturb_lat_m{0.45};
    double perturb_yaw_deg{25.0};

    // Edge device & live 3D URDF configuration
    std::string device_profile{"auto"};
    int marker_stride{2};
    std::string urdf_compute{"jetson"};
    std::string urdf_detail{"full"};
    bool urdf_bumpers{true};
    bool urdf_lidar{true};
    bool urdf_camera{true};
    bool urdf_imu{true};
  };

  struct WebSharedState
  {
    std::mutex mutex;
    SimTelemetry sim;
    CtrlTelemetry ctrl;
    OdomSnapshot odom;
    ModuleSnapshot modules;
    ModuleSnapshot cmd_modules;
    SceneSnapshot scene;
    ParamMirror params;

    swerve_lqr::HostDeviceInfo local_host;
    swerve_lqr::HostHealthSample local_health;

    std::uint64_t param_rev{1};
    std::uint64_t toast_seq{0};
    std::string toast_text{"Ready — Embedded 3D Web-RViz & Mission Control online"};
    std::uint64_t select_custom_seq{0};

    void pushToastLocked(const std::string &msg)
    {
      if (!msg.empty())
      {
        ++toast_seq;
        toast_text = msg;
      }
    }

    void applyParameterValueLocked(
        const std::string &name,
        const rcl_interfaces::msg::ParameterValue &val);
  };

  struct HttpResponse
  {
    int status{200};
    std::string status_text{"OK"};
    std::string content_type{"application/json; charset=utf-8"};
    std::string extra_headers;
    std::string body;
  };

} // namespace swerve_lqr_web
