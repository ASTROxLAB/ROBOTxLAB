#pragma once

// ============================================================================
// Module: swerve_web.hpp
// Purpose: Declaration of SwerveWebNode, bridging ROS 2 topics/services/params
//          to a standalone HTTP/1.1 + Server-Sent Events (SSE) Web App.
//
// File Map of src/web/:
//   - web_json.hpp / .cpp        : Locale-safe JSON parser & serializer helpers
//   - web_types.hpp              : Shared telemetry & parameter mirror structs
//   - swerve_web.hpp / .cpp      : Node lifecycle, 25 Hz timer, package paths
//   - web_ros_sync.cpp           : ROS 2 subscriptions & parameter event sync
//   - web_state_json.cpp         : Real-time SSE JSON state + DARE builder
//   - web_http_server.cpp        : POSIX TCP listen/accept loop & SSE broadcast
//   - web_http_client.cpp        : HTTP/1.1 keep-alive parser & static files
//   - web_actions.cpp            : REST control actions, teleop, params, poses
//   - web_urdf_loader.cpp        : Safe xacro runner & live 3D URDF hot-reload
//   - web_yaml_io.cpp            : ROS 2 parameter YAML import & export
// ============================================================================

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "swerve_lqr_controller/device_profile.hpp"
#include "web_json.hpp"
#include "web_types.hpp"

namespace swerve_lqr_web
{

  class SwerveWebNode : public rclcpp::Node
  {
  public:
    SwerveWebNode();
    ~SwerveWebNode() override;

    static std::string findPackageShareDir();

  private:
    // swerve_web.cpp
    void onBroadcastTick();

    // web_ros_sync.cpp
    void initRosInterfaces();
    void requestInitialSync();

    // web_state_json.cpp
    std::string buildStateJson();
    std::string buildSceneJson();

    // web_http_server.cpp & web_http_client.cpp
    void startHttpServer();
    void stopHttpServer();
    void acceptLoop();
    void handleClientConnection(int client_fd);
    void broadcastSse(const std::string &json_payload);
    HttpResponse routeHttpRequest(
        const std::string &method,
        const std::string &path,
        const std::string &body);
    HttpResponse serveStaticAsset(const std::string &url_path);

    // web_actions.cpp, web_urdf_loader.cpp & web_yaml_io.cpp
    HttpResponse handleActionJson(const std::string &body);
    HttpResponse handleImportYaml(const std::string &yaml_body);
    HttpResponse handleExportYaml();
    void sendCtrlParams(const std::vector<rcl_interfaces::msg::Parameter> &params);
    void sendSimParams(const std::vector<rcl_interfaces::msg::Parameter> &params);
    void callSetBool(
        const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr &client,
        bool value,
        const std::string &not_ready_err);
    void callTrigger(
        const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &client,
        const std::string &not_ready_err,
        bool select_custom_on_ok = false);
    void publishTeleportPose(double x, double y, double yaw_rad);
    void publishClickedWaypoint(double x, double y);
    void publishManualTeleop(double vx, double vy, double omega);
    bool reloadUrdfViaXacro(
        const std::string &compute_platform,
        const std::string &detail_level,
        bool bumpers,
        bool lidar,
        bool camera,
        bool imu,
        std::string &msg_out);

    std::shared_ptr<WebSharedState> shared_;
    std::string host_{"0.0.0.0"};
    int port_{8080};
    std::string web_root_;

    swerve_lqr::HostHealthSampler local_health_sampler_;
    std::chrono::steady_clock::time_point last_local_health_{};
    bool ctrl_sync_done_{false};
    bool sim_sync_done_{false};
    std::chrono::steady_clock::time_point last_sync_attempt_{};

    // ROS 2 subscriptions & publishers
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sim_status_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr module_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr module_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr markers_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr pred_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ref_path_sub_;
    rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr param_event_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr manual_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr clicked_pt_pub_;

    // ROS 2 service clients
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr pause_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr step_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr shutdown_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr perturb_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_trail_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pop_wp_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_wp_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr apply_wp_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr xlock_client_;

    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr ctrl_set_client_;
    rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr ctrl_get_client_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr sim_set_client_;
    rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr sim_get_client_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr rsp_set_client_;

    rclcpp::TimerBase::SharedPtr broadcast_timer_;

    // Embedded HTTP/SSE server sockets & worker tracking
    struct HttpWorkerSlot
    {
      std::thread thread;
      std::atomic<bool> finished{false};
      int fd{-1};
    };

    std::atomic<bool> server_running_{false};
    std::atomic<int> shutdown_countdown_ticks_{0};
    int listen_fd_{-1};
    std::thread accept_thread_;

    std::mutex sse_mutex_;
    std::vector<int> sse_clients_;

    std::mutex workers_mutex_;
    std::vector<std::shared_ptr<HttpWorkerSlot>> worker_slots_;
  };

} // namespace swerve_lqr_web
