#include "swerve_ctrl.hpp"

#include <string>

#include "swerve_lqr_controller/heading_ref.hpp"

namespace swerve_lqr
{

  // Applies one (validated) parameter. Returns true if the reference must be re-profiled.
  bool SwerveCtrl::applyParam(const rclcpp::Parameter &param, LqrParams &config)
  {
    const std::string &name = param.get_name();
    if (name == "wheelbase")
    {
      config.swerve.wheelbase = param.as_double();
    }
    else if (name == "trackwidth")
    {
      config.swerve.trackwidth = param.as_double();
    }
    else if (name == "max_wheel_speed")
    {
      config.swerve.wheel_v_max = param.as_double();
    }
    else if (name == "azimuth_optimization")
    {
      config.swerve.azimuth_opt = param.as_bool();
    }
    else if (name == "cosine_scaling")
    {
      config.swerve.cosine_scale = param.as_bool();
    }
    else if (name == "desaturate_and_discretize")
    {
      config.swerve.desaturate = param.as_bool();
    }
    else if (name == "max_omega")
    {
      config.max_omega = param.as_double();
    }
    else if (name == "max_alpha")
    {
      config.max_alpha = param.as_double();
    }
    else if (name == "max_jerk")
    {
      config.max_jerk = param.as_double();
    }
    else if (name == "v_max")
    {
      config.profiler.v_max = param.as_double();
      return true;
    }
    else if (name == "a_acc")
    {
      config.profiler.a_acc = param.as_double();
      return true;
    }
    else if (name == "a_dec")
    {
      config.profiler.a_dec = param.as_double();
      return true;
    }
    else if (name == "a_lat")
    {
      config.profiler.a_lat = param.as_double();
      return true;
    }
    else if (name == "profile")
    {
      config.profiler.profile = param.as_string();
      return true;
    }
    else if (name == "heading_mode")
    {
      config.heading_mode = parseHeading(param.as_string());
    }
    else if (name == "run_mode")
    {
      config.loop_mode = (param.as_string() == "loop");
      config.profiler.stop_at_goal = !config.loop_mode;
      return true;
    }
    else if (name == "zero_overshoot")
    {
      config.no_overshoot = param.as_bool();
    }
    else if (name == "use_feedforward")
    {
      config.feedforward = param.as_bool();
    }
    else if (name == "q_pos")
    {
      config.q_pos = param.as_double();
    }
    else if (name == "q_vel")
    {
      config.q_vel = param.as_double();
    }
    else if (name == "r_acc")
    {
      config.r_acc = param.as_double();
    }
    else if (name == "q_yaw")
    {
      config.q_yaw = param.as_double();
    }
    else if (name == "q_omega")
    {
      config.q_omega = param.as_double();
    }
    else if (name == "goal_pos_tolerance")
    {
      config.goal_pos_tol = param.as_double();
    }
    else if (name == "goal_vel_tolerance")
    {
      config.goal_vel_tol = param.as_double();
    }
    else if (name == "prediction_horizon_s")
    {
      horizon_s_ = param.as_double();
    }
    else if (name == "odom_frame")
    {
      odom_frame_ = param.as_string();
    }
    return false;
  }

} // namespace swerve_lqr
