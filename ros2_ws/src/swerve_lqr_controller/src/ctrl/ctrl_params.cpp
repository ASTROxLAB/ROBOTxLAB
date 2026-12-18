#include "swerve_ctrl.hpp"

#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr
{

  void SwerveCtrl::loadParams()
  {
    // The control rate fixes the LQR discretization step, so it can only be set at startup.
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    read_only.description =
        "Control loop rate [Hz]; sets the LQR discretization step (startup only)";
    rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0, read_only);
    requireValid(rclcpp::Parameter("control_rate_hz", rate_hz_));
    params_.dt = 1.0 / rate_hz_;

    // Every other parameter is declared once here and applied through applyParam(), the
    // same function the runtime `ros2 param set` callback uses.
    const LqrParams defaults;
    const auto declare = [this](const std::string &name, const auto &default_val,
                                bool startup_only = false)
    {
      using T = std::decay_t<decltype(default_val)>;
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = startup_only;
      const rclcpp::Parameter param(name, declare_parameter<T>(name, default_val, descriptor));
      requireValid(param);
      applyParam(param, params_);
    };
    // The geometry describes the robot and must match it (or swerve_sim_node): it scales the
    // yaw rate the robot actually turns at, and a controller wheelbase ~12 % larger than the
    // robot's already makes the yaw loop spin the robot. So it is fixed at startup as well.
    declare("wheelbase", defaults.swerve.wheelbase, true);
    declare("trackwidth", defaults.swerve.trackwidth, true);
    declare("max_wheel_speed", defaults.swerve.wheel_v_max);
    declare("azimuth_optimization", defaults.swerve.azimuth_opt);
    declare("cosine_scaling", defaults.swerve.cosine_scale);
    declare("desaturate_and_discretize", defaults.swerve.desaturate);
    declare("max_omega", defaults.max_omega);
    declare("max_alpha", defaults.max_alpha);
    declare("max_jerk", defaults.max_jerk);
    declare("v_max", defaults.profiler.v_max);
    declare("a_acc", defaults.profiler.a_acc);
    declare("a_dec", defaults.profiler.a_dec);
    declare("a_lat", defaults.profiler.a_lat);
    declare("profile", defaults.profiler.profile);
    declare("heading_mode", std::string{"tangent"});
    declare("run_mode", std::string{"single"});
    declare("zero_overshoot", defaults.no_overshoot);
    declare("use_feedforward", defaults.feedforward);
    declare("q_pos", defaults.q_pos);
    declare("q_vel", defaults.q_vel);
    declare("r_acc", defaults.r_acc);
    declare("q_yaw", defaults.q_yaw);
    declare("q_omega", defaults.q_omega);
    declare("goal_pos_tolerance", defaults.goal_pos_tol);
    declare("goal_vel_tolerance", defaults.goal_vel_tol);
    declare("prediction_horizon_s", 1.6);
    declare("odom_frame", std::string{"odom"});
  }

  // Returns why a value is invalid, or an empty string if it is valid.
  std::string SwerveCtrl::checkParam(const rclcpp::Parameter &param)
  {
    const std::string &name = param.get_name();
    const auto one_of = [&](std::initializer_list<const char *> allowed)
    {
      std::string options;
      for (const char *choice : allowed)
      {
        if (param.as_string() == choice)
        {
          return std::string{};
        }
        options += (options.empty() ? "" : " | ") + std::string(choice);
      }
      return "parameter '" + name + "' is '" + param.as_string() + "'; expected one of: " + options;
    };
    if (name == "profile")
    {
      return one_of({"scurve", "trap"});
    }
    if (name == "heading_mode")
    {
      return one_of({"tangent", "crab", "spin"});
    }
    if (name == "run_mode")
    {
      return one_of({"single", "loop"});
    }
    // Every floating-point parameter of this node is a positive physical quantity or weight.
    if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
        !(std::isfinite(param.as_double()) && param.as_double() > 0.0))
    {
      return "parameter '" + name + "' must be a positive number";
    }
    return {};
  }

  void SwerveCtrl::requireValid(const rclcpp::Parameter &param)
  {
    if (const std::string error = checkParam(param); !error.empty())
    {
      throw std::invalid_argument(error);
    }
  }

  rcl_interfaces::msg::SetParametersResult SwerveCtrl::onParamsSet(
      const std::vector<rclcpp::Parameter> &updates)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : updates)
    {
      if (const std::string error = checkParam(param); !error.empty())
      {
        result.successful = false;
        result.reason = error;
        return result; // reject the whole batch; nothing has been applied yet
      }
    }

    bool rebuild_traj = false;
    for (const auto &param : updates)
    {
      rebuild_traj = applyParam(param, params_) || rebuild_traj;
    }

    controller_.setParams(params_);
    if (rebuild_traj && path_points_.size() >= 2)
    {
      auto traj = trajFromPath(path_points_, params_.profiler, path_closed_);
      controller_.loadTraj(traj);
      warnOpenLoop();
    }

    RCLCPP_INFO(
        get_logger(),
        "Updated LQR params -> K_xy=[%.2f, %.2f] (zeta=%.2f) K_yaw=[%.2f, %.2f]",
        controller_.dareGainXY().kp, controller_.dareGainXY().kv, controller_.dareGainXY().zeta,
        controller_.dareGainYaw().kp, controller_.dareGainYaw().kv);
    return result;
  }

} // namespace swerve_lqr
