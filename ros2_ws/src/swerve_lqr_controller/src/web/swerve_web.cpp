#include "swerve_web.hpp"

// ============================================================================
// Module: swerve_web.cpp
// Purpose: SwerveWebNode startup, ROS 2 share path resolution, 25 Hz SSE
//          broadcast loop, and executable entry point main().
// ============================================================================

#include <chrono>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
#include <ament_index_cpp/get_package_share_path.hpp>
#define SWERVE_HAS_SHARE_PATH 1
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#define SWERVE_HAS_SHARE_PATH 0
#endif

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace swerve_lqr_web
{

  namespace
  {
    void tryOpenBrowserAsync(int port)
    {
      const char *disp = std::getenv("DISPLAY");
      const char *wdisp = std::getenv("WAYLAND_DISPLAY");
      if ((!disp || disp[0] == '\0') && (!wdisp || wdisp[0] == '\0'))
      {
        return;
      }
      const pid_t pid = ::fork();
      if (pid == 0)
      {
        const std::string url = "http://localhost:" + std::to_string(port);
        char prog[] = "xdg-open";
        std::vector<char> url_buf(url.begin(), url.end());
        url_buf.push_back('\0');
        char *argv[] = {prog, url_buf.data(), nullptr};
        ::execvp("xdg-open", argv);
        ::_exit(0);
      }
    }
  } // namespace

  std::string SwerveWebNode::findPackageShareDir()
  {
#if SWERVE_HAS_SHARE_PATH
    return ament_index_cpp::get_package_share_path("swerve_lqr_controller").string();
#else
    return ament_index_cpp::get_package_share_directory("swerve_lqr_controller");
#endif
  }

  SwerveWebNode::SwerveWebNode()
      : Node("swerve_web_node"),
        shared_(std::make_shared<WebSharedState>())
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    host_ = declare_parameter<std::string>("host", "0.0.0.0", fixed);
    port_ = static_cast<int>(declare_parameter<int>("port", 8080, fixed));
    web_root_ = declare_parameter<std::string>("web_root", "", fixed);
    const bool open_browser = declare_parameter<bool>("open_browser", false, fixed);

    if (port_ < 1 || port_ > 65535)
    {
      throw std::invalid_argument("parameter 'port' must be between 1 and 65535");
    }

    if (web_root_.empty())
    {
      web_root_ = (std::filesystem::path(findPackageShareDir()) / "web").string();
    }

    shared_->local_host = swerve_lqr::detectHostDevice();
    shared_->local_health =
        local_health_sampler_.sample(shared_->local_host.detected_kind);
    last_local_health_ = std::chrono::steady_clock::now();

    initRosInterfaces();
    startHttpServer();

    broadcast_timer_ = create_wall_timer(
        std::chrono::milliseconds(40),
        [this]()
        { onBroadcastTick(); });

    RCLCPP_INFO(
        get_logger(),
        "Swerve LQR Web Control Station + Embedded 3D Web-RViz ready -> http://localhost:%d (bind %s:%d)",
        port_, host_.c_str(), port_);

    if (open_browser)
    {
      tryOpenBrowserAsync(port_);
    }
  }

  SwerveWebNode::~SwerveWebNode()
  {
    if (broadcast_timer_)
    {
      broadcast_timer_->cancel();
    }
    stopHttpServer();
  }

  void SwerveWebNode::onBroadcastTick()
  {
    if (!ctrl_sync_done_ || !sim_sync_done_)
    {
      requestInitialSync();
    }

    const auto now_tp = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_tp - last_local_health_).count() >= 1.0)
    {
      const auto sample = local_health_sampler_.sample(shared_->local_host.detected_kind);
      last_local_health_ = now_tp;
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->local_health = sample;
    }

    bool has_clients = false;
    {
      std::lock_guard<std::mutex> lock(sse_mutex_);
      has_clients = !sse_clients_.empty();
    }
    if (has_clients)
    {
      broadcastSse(buildStateJson());
    }

    if (shutdown_countdown_ticks_.load() > 0 &&
        shutdown_countdown_ticks_.fetch_sub(1) == 1)
    {
      RCLCPP_INFO(get_logger(), "Shutdown requested from Web Control Panel — exiting");
      rclcpp::shutdown();
    }
  }

} // namespace swerve_lqr_web

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try
  {
    rclcpp::spin(std::make_shared<swerve_lqr_web::SwerveWebNode>());
  }
  catch (const std::exception &error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("swerve_web_node"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
