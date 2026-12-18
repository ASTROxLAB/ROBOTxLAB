#include "swerve_web.hpp"

// ============================================================================
// Module: web_urdf_loader.cpp
// Purpose: Executes xacro safely via POSIX fork/execvp pipes (no shell) and
//          pushes updated 3D URDF XML live to /robot_state_publisher so RViz2
//          updates the 3D robot model immediately.
// ============================================================================

#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <rcl_interfaces/msg/parameter_type.hpp>

namespace swerve_lqr_web
{

  namespace
  {
    std::string trimText(const std::string &s)
    {
      std::size_t a = 0;
      while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a])))
      {
        ++a;
      }
      std::size_t b = s.size();
      while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1])))
      {
        --b;
      }
      return s.substr(a, b - a);
    }

    bool runXacroProcess(
        const std::vector<std::string> &args,
        std::string &stdout_out,
        std::string &stderr_out)
    {
      int out_pipe[2]{-1, -1};
      int err_pipe[2]{-1, -1};
      if (::pipe(out_pipe) != 0)
      {
        stderr_out = "pipe() failed";
        return false;
      }
      if (::pipe(err_pipe) != 0)
      {
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        stderr_out = "pipe() failed";
        return false;
      }

      const pid_t pid = ::fork();
      if (pid < 0)
      {
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        stderr_out = "fork() failed";
        return false;
      }

      if (pid == 0)
      {
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);

        std::vector<char *> argv;
        argv.reserve(args.size() + 2);
        std::string prog = "xacro";
        argv.push_back(prog.data());
        std::vector<std::string> copy_args = args;
        for (auto &s : copy_args)
        {
          argv.push_back(s.data());
        }
        argv.push_back(nullptr);
        ::execvp("xacro", argv.data());
        const char *fail_msg = "execvp(xacro) failed";
        if (::write(STDERR_FILENO, fail_msg, std::strlen(fail_msg)) < 0)
        {
        }
        ::_exit(127);
      }

      ::close(out_pipe[1]);
      ::close(err_pipe[1]);

      const auto setNonBlock = [](int fd)
      {
        const int fl = ::fcntl(fd, F_GETFL, 0);
        if (fl >= 0)
        {
          ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        }
      };
      setNonBlock(out_pipe[0]);
      setNonBlock(err_pipe[0]);

      stdout_out.clear();
      stderr_out.clear();
      bool out_open = true;
      bool err_open = true;
      const auto t0 = std::chrono::steady_clock::now();

      auto drainPipe = [](int fd, std::string &dst, bool &is_open)
      {
        char buf[4096];
        while (true)
        {
          const ssize_t n = ::read(fd, buf, sizeof(buf));
          if (n > 0)
          {
            dst.append(buf, static_cast<std::size_t>(n));
          }
          else if (n == 0)
          {
            is_open = false;
            break;
          }
          else
          {
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
            {
              is_open = false;
            }
            break;
          }
        }
      };

      while (out_open || err_open)
      {
        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (elapsed_ms > 3500.0)
        {
          ::kill(pid, SIGKILL);
          break;
        }

        std::array<pollfd, 2> pfds{};
        nfds_t nfds = 0;
        if (out_open)
        {
          pfds[nfds].fd = out_pipe[0];
          pfds[nfds].events = POLLIN;
          ++nfds;
        }
        if (err_open)
        {
          pfds[nfds].fd = err_pipe[0];
          pfds[nfds].events = POLLIN;
          ++nfds;
        }
        ::poll(pfds.data(), nfds, 80);

        if (out_open)
          drainPipe(out_pipe[0], stdout_out, out_open);
        if (err_open)
          drainPipe(err_pipe[0], stderr_out, err_open);
      }

      ::close(out_pipe[0]);
      ::close(err_pipe[0]);

      int wstatus = 0;
      ::waitpid(pid, &wstatus, 0);
      return WIFEXITED(wstatus) && (WEXITSTATUS(wstatus) == 0);
    }
  } // namespace

  bool SwerveWebNode::reloadUrdfViaXacro(
      const std::string &compute_platform,
      const std::string &detail_level,
      bool bumpers,
      bool lidar,
      bool camera,
      bool imu,
      std::string &msg_out)
  {
    const bool valid_compute =
        (compute_platform == "jetson" || compute_platform == "nuc" ||
         compute_platform == "rpi" || compute_platform == "generic");
    const bool valid_detail = (detail_level == "full" || detail_level == "lite");
    if (!valid_compute || !valid_detail)
    {
      msg_out = "Invalid compute_platform or detail_level for URDF reload";
      return false;
    }

    if (!rsp_set_client_ || !rsp_set_client_->service_is_ready())
    {
      msg_out = "/robot_state_publisher/set_parameters service is not running";
      return false;
    }

    double wb = 0.60, tw = 0.60, wr = 0.08;
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      wb = shared_->params.wheelbase;
      tw = shared_->params.trackwidth;
      wr = shared_->params.wheel_radius;
      shared_->params.urdf_compute = compute_platform;
      shared_->params.urdf_detail = detail_level;
      shared_->params.urdf_bumpers = bumpers;
      shared_->params.urdf_lidar = lidar;
      shared_->params.urdf_camera = camera;
      shared_->params.urdf_imu = imu;
      ++shared_->param_rev;
    }

    std::string pkg_share;
    try
    {
      pkg_share = findPackageShareDir();
    }
    catch (const std::exception &e)
    {
      msg_out = std::string("Cannot locate swerve_lqr_controller share dir: ") + e.what();
      return false;
    }

    const std::filesystem::path xacro_path =
        std::filesystem::path(pkg_share) / "urdf" / "swerve_robot.urdf.xacro";
    if (!std::filesystem::exists(xacro_path))
    {
      msg_out = "URDF xacro file not found: " + xacro_path.string();
      return false;
    }

    const std::vector<std::string> args = {
        xacro_path.string(),
        "wheelbase:=" + jsonNum(wb, 3),
        "trackwidth:=" + jsonNum(tw, 3),
        "wheel_radius:=" + jsonNum(wr, 3),
        "compute_platform:=" + compute_platform,
        "detail_level:=" + detail_level,
        std::string("enable_bumpers:=") + (bumpers ? "true" : "false"),
        std::string("enable_lidar:=") + (lidar ? "true" : "false"),
        std::string("enable_camera:=") + (camera ? "true" : "false"),
        std::string("enable_imu:=") + (imu ? "true" : "false"),
    };

    std::string urdf_xml, err_text;
    if (!runXacroProcess(args, urdf_xml, err_text))
    {
      msg_out = "xacro failed: " + (err_text.empty() ? std::string("process error") : trimText(err_text));
      return false;
    }
    if (urdf_xml.find("<robot") == std::string::npos)
    {
      msg_out = "xacro produced invalid URDF XML output";
      return false;
    }

    rcl_interfaces::msg::Parameter p;
    p.name = "robot_description";
    p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    p.value.string_value = urdf_xml;

    auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    req->parameters.push_back(std::move(p));
    std::weak_ptr<WebSharedState> weak_state = shared_;
    rsp_set_client_->async_send_request(
        req,
        [weak_state](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture fut)
        {
          if (auto st = weak_state.lock())
          {
            const auto resp = fut.get();
            std::lock_guard<std::mutex> lock(st->mutex);
            if (!resp->results.empty() && resp->results.front().successful)
            {
              st->pushToastLocked("Reloaded live 3D URDF on /robot_state_publisher (visible in RViz2)");
            }
            else
            {
              st->pushToastLocked("robot_state_publisher rejected URDF update");
            }
          }
        });

    msg_out = "Submitted live 3D URDF reload to /robot_state_publisher";
    return true;
  }

} // namespace swerve_lqr_web
