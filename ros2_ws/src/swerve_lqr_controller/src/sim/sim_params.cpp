#include "swerve_sim.hpp"

// ============================================================================
// Module: sim/sim_params.cpp
// Purpose: Startup and runtime ROS 2 parameter validation and dynamic
//          application for SwerveSim (tracks, profiler, HIL faults & device).
// ============================================================================

#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <vector>

namespace swerve_lqr
{

  void SwerveSim::requireOneOf(
      const std::string &name, const std::string &value,
      std::initializer_list<const char *> allowed)
  {
    std::string options;
    for (const char *choice : allowed)
    {
      if (value == choice)
      {
        return;
      }
      options += (options.empty() ? "" : " | ") + std::string(choice);
    }
    throw std::invalid_argument(
        "parameter '" + name + "' is '" + value + "'; expected one of: " + options);
  }

  void SwerveSim::requirePos(const std::string &name, double value)
  {
    if (!(std::isfinite(value) && value > 0.0))
    {
      throw std::invalid_argument("parameter '" + name + "' must be a positive number");
    }
  }

  rcl_interfaces::msg::SetParametersResult SwerveSim::onParamsSet(
      const std::vector<rclcpp::Parameter> &updates)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    const auto validate_one_of = [&](const rclcpp::Parameter &p,
                                     std::initializer_list<const char *> allowed) -> std::string
    {
      std::string opts;
      for (const char *c : allowed)
      {
        if (p.as_string() == c)
        {
          return {};
        }
        opts += (opts.empty() ? "" : " | ") + std::string(c);
      }
      return "parameter '" + p.get_name() + "' is '" + p.as_string() +
             "'; expected one of: " + opts;
    };

    for (const auto &param : updates)
    {
      const std::string &name = param.get_name();
      if (name == "preset")
      {
        const std::string err = validate_one_of(
            param, {"scurve", "corner90", "slalom", "sprint", "circuit", "figure8", "custom"});
        if (!err.empty())
        {
          result.successful = false;
          result.reason = err;
          return result;
        }
        if (param.as_string() == "custom" && active_custom_waypoints_.size() < 2)
        {
          result.successful = false;
          result.reason = "preset 'custom' requires at least 2 applied custom waypoints";
          return result;
        }
      }
      else if (name == "run_mode")
      {
        const std::string err = validate_one_of(param, {"single", "loop"});
        if (!err.empty())
        {
          result.successful = false;
          result.reason = err;
          return result;
        }
      }
      else if (name == "heading_mode")
      {
        const std::string err = validate_one_of(param, {"tangent", "crab", "spin"});
        if (!err.empty())
        {
          result.successful = false;
          result.reason = err;
          return result;
        }
      }
      else if (name == "profile")
      {
        const std::string err = validate_one_of(param, {"scurve", "trap"});
        if (!err.empty())
        {
          result.successful = false;
          result.reason = err;
          return result;
        }
      }
      else if (name == "device_profile")
      {
        const std::string err = validate_one_of(
            param, {"auto", "desktop", "intel_nuc", "raspberry_pi", "jetson"});
        if (!err.empty())
        {
          result.successful = false;
          result.reason = err;
          return result;
        }
      }
      else if (name == "odom_pos_noise_std" || name == "odom_vel_noise_std" ||
               name == "odom_yaw_noise_std")
      {
        if (!(std::isfinite(param.as_double()) && param.as_double() >= 0.0 && param.as_double() <= 1.0))
        {
          result.successful = false;
          result.reason = "parameter '" + name + "' must be between 0.0 and 1.0";
          return result;
        }
      }
      else if (name == "perturb_lat_m")
      {
        if (!(std::isfinite(param.as_double()) && std::abs(param.as_double()) <= 3.0))
        {
          result.successful = false;
          result.reason = "parameter 'perturb_lat_m' must be within [-3.0, 3.0] m";
          return result;
        }
      }
      else if (name == "perturb_yaw_deg")
      {
        if (!(std::isfinite(param.as_double()) && std::abs(param.as_double()) <= 180.0))
        {
          result.successful = false;
          result.reason = "parameter 'perturb_yaw_deg' must be within [-180, 180] deg";
          return result;
        }
      }
      else if (name == "drive_gain")
      {
        if (!(std::isfinite(param.as_double()) && param.as_double() >= 0.5 && param.as_double() <= 1.5))
        {
          result.successful = false;
          result.reason = "parameter 'drive_gain' must be within [0.5, 1.5]";
          return result;
        }
      }
      else if (name == "cmd_latency_ticks")
      {
        if (param.as_int() < 0 || param.as_int() > 12)
        {
          result.successful = false;
          result.reason = "parameter 'cmd_latency_ticks' must be between 0 and 12";
          return result;
        }
      }
      else if (name == "marker_stride")
      {
        if (param.as_int() < 1 || param.as_int() > 20)
        {
          result.successful = false;
          result.reason = "parameter 'marker_stride' must be between 1 and 20";
          return result;
        }
      }
      else if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
               !(std::isfinite(param.as_double()) && param.as_double() > 0.0))
      {
        result.successful = false;
        result.reason = "parameter '" + name + "' must be a positive number";
        return result;
      }
    }

    bool need_reset = false;
    bool need_reprofile = false;
    SwerveParams swerve = kinematics_.parameters();
    bool swerve_changed = false;

    for (const auto &param : updates)
    {
      const std::string &name = param.get_name();
      if (name == "preset" && preset_ != param.as_string())
      {
        preset_ = param.as_string();
        need_reset = true;
      }
      else if (name == "run_mode" && run_mode_ != param.as_string())
      {
        run_mode_ = param.as_string();
        loop_mode_ = (run_mode_ == "loop");
        need_reset = true;
      }
      else if (name == "heading_mode")
        yaw_mode_ = parseHeading(param.as_string());
      else if (name == "v_max")
      {
        profiler_.v_max = param.as_double();
        need_reprofile = true;
      }
      else if (name == "a_acc")
      {
        profiler_.a_acc = param.as_double();
        need_reprofile = true;
      }
      else if (name == "a_dec")
      {
        profiler_.a_dec = param.as_double();
        need_reprofile = true;
      }
      else if (name == "a_lat")
      {
        profiler_.a_lat = param.as_double();
        need_reprofile = true;
      }
      else if (name == "profile")
      {
        profiler_.profile = param.as_string();
        need_reprofile = true;
      }
      else if (name == "module_slew_rate")
      {
        swerve.slew_rate = param.as_double();
        swerve_changed = true;
      }
      else if (name == "module_accel_lim")
      {
        swerve.accel_limit = param.as_double();
        swerve_changed = true;
      }
      else if (name == "drive_gain")
        drive_gain_ = param.as_double();
      else if (name == "odom_pos_noise_std")
        odom_pos_noise_std_ = param.as_double();
      else if (name == "odom_vel_noise_std")
        odom_vel_noise_std_ = param.as_double();
      else if (name == "odom_yaw_noise_std")
        odom_yaw_noise_std_ = param.as_double();
      else if (name == "cmd_latency_ticks")
      {
        cmd_latency_ticks_ = static_cast<int>(param.as_int());
        cmd_delay_queue_.clear();
      }
      else if (name == "perturb_lat_m")
        perturb_lat_m_ = param.as_double();
      else if (name == "perturb_yaw_deg")
        perturb_yaw_deg_ = param.as_double();
      else if (name == "manual_override")
      {
        const bool next_manual = param.as_bool();
        if (manual_override_ != next_manual)
        {
          manual_override_ = next_manual;
          manual_twist_ = {};
          cmd_delay_queue_.clear();
          if (!manual_override_)
          {
            finished_ = false;
            if (!paused_)
              sendOdom(now());
          }
          sendStatus();
        }
      }
      else if (name == "device_profile")
      {
        device_profile_str_ = param.as_string();
        active_device_ = parseDeviceKind(device_profile_str_);
        latest_health_ = health_sampler_.sample(active_device_);
      }
      else if (name == "marker_stride")
        marker_stride_ = static_cast<int>(param.as_int());
    }

    if (swerve_changed)
      kinematics_.setParams(swerve);
    if (need_reset)
    {
      resetRun(true);
      RCLCPP_INFO(
          get_logger(), "Switched simulation -> preset='%s', run_mode='%s' (%.2f m, closed=%s)",
          preset_.c_str(), run_mode_.c_str(), ref_traj_.total_s,
          ref_traj_.is_closed ? "true" : "false");
    }
    else if (need_reprofile)
    {
      rebuildTrajectory();
      sendMarkers(now());
      sendStatus();
    }
    return result;
  }

} // namespace swerve_lqr
