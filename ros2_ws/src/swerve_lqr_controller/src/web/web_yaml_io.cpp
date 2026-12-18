#include "swerve_web.hpp"

// ============================================================================
// Module: web_yaml_io.cpp
// Purpose: Parses uploaded ROS 2 parameter YAML files into live controller and
//          simulator parameter updates, and exports ready-to-launch YAML files.
// ============================================================================

#include <cctype>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_type.hpp>

namespace swerve_lqr_web
{

  namespace
  {
    std::string trimYaml(const std::string &s)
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
  } // namespace

  HttpResponse SwerveWebNode::handleImportYaml(const std::string &yaml_body)
  {
    enum class Section
    {
      None,
      Ctrl,
      Sim
    };
    Section sec = Section::None;
    int applied_count = 0;

    std::vector<rcl_interfaces::msg::Parameter> ctrl_batch;
    std::vector<rcl_interfaces::msg::Parameter> sim_batch;

    std::istringstream iss(yaml_body);
    std::string line;
    while (std::getline(iss, line))
    {
      const auto hash_pos = line.find('#');
      if (hash_pos != std::string::npos)
      {
        line = line.substr(0, hash_pos);
      }
      const std::string trimmed = trimYaml(line);
      if (trimmed.empty() || trimmed == "ros__parameters:")
      {
        continue;
      }
      if (trimmed == "swerve_lqr_controller:")
      {
        sec = Section::Ctrl;
        continue;
      }
      if (trimmed == "swerve_sim_node:")
      {
        sec = Section::Sim;
        continue;
      }

      const auto colon = trimmed.find(':');
      if (colon == std::string::npos || sec == Section::None)
      {
        continue;
      }
      const std::string key = trimYaml(trimmed.substr(0, colon));
      const std::string raw_val = trimYaml(trimmed.substr(colon + 1));
      if (raw_val.empty())
      {
        continue;
      }

      // Skip read-only startup geometry & rate parameters
      if (key == "control_rate_hz" || key == "sim_rate_hz" || key == "wheelbase" ||
          key == "trackwidth" || key == "wheel_radius" || key == "odom_frame" ||
          key == "base_frame" || key == "exit_on_goal" || key == "start_paused")
      {
        continue;
      }

      rcl_interfaces::msg::Parameter param;
      param.name = key;
      bool parsed = false;

      if (raw_val.size() >= 2 &&
          ((raw_val.front() == '"' && raw_val.back() == '"') ||
           (raw_val.front() == '\'' && raw_val.back() == '\'')))
      {
        param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
        param.value.string_value = raw_val.substr(1, raw_val.size() - 2);
        parsed = true;
      }
      else if (raw_val == "true" || raw_val == "false")
      {
        param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
        param.value.bool_value = (raw_val == "true");
        parsed = true;
      }
      else
      {
        std::istringstream vss(raw_val);
        vss.imbue(std::locale::classic());
        double dval = 0.0;
        if ((vss >> dval) && std::isfinite(dval))
        {
          if (key == "cmd_latency_ticks" || key == "marker_stride")
          {
            param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
            param.value.integer_value = static_cast<std::int64_t>(std::llround(dval));
          }
          else
          {
            param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
            param.value.double_value = dval;
          }
          parsed = true;
        }
      }

      if (!parsed)
      {
        continue;
      }

      if (sec == Section::Ctrl)
        ctrl_batch.push_back(param);
      else if (sec == Section::Sim)
        sim_batch.push_back(param);

      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->applyParameterValueLocked(param.name, param.value);
      }
      ++applied_count;
    }

    sendCtrlParams(ctrl_batch);
    sendSimParams(sim_batch);

    const std::string msg = "Imported " + std::to_string(applied_count) + " ROS 2 parameters from YAML";
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      ++shared_->param_rev;
      shared_->pushToastLocked(msg);
    }

    HttpResponse r;
    r.body = "{\"ok\":true,\"message\":\"" + jsonEscape(msg) + "\"}";
    return r;
  }

  HttpResponse SwerveWebNode::handleExportYaml()
  {
    ParamMirror pm;
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      pm = shared_->params;
    }

    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed;
    oss << "swerve_lqr_controller:\n"
        << "  ros__parameters:\n"
        << "    control_rate_hz: " << std::setprecision(1) << pm.control_rate_hz << "\n"
        << "    wheelbase: " << std::setprecision(3) << pm.wheelbase << "\n"
        << "    trackwidth: " << pm.trackwidth << "\n"
        << "    max_wheel_speed: " << pm.max_wheel_speed << "\n"
        << "    max_omega: 4.000\n"
        << "    max_alpha: 8.000\n"
        << "    max_jerk: " << pm.max_jerk << "\n"
        << "    v_max: " << pm.v_max << "\n"
        << "    a_acc: " << pm.a_acc << "\n"
        << "    a_dec: " << pm.a_dec << "\n"
        << "    a_lat: " << pm.a_lat << "\n"
        << "    profile: \"" << pm.profile << "\"\n"
        << "    heading_mode: \"" << pm.heading_mode << "\"\n"
        << "    run_mode: \"" << pm.run_mode << "\"\n"
        << "    zero_overshoot: " << (pm.zero_overshoot ? "true" : "false") << "\n"
        << "    use_feedforward: " << (pm.use_feedforward ? "true" : "false") << "\n"
        << "    q_pos: " << pm.q_pos << "\n"
        << "    q_vel: " << pm.q_vel << "\n"
        << "    r_acc: " << pm.r_acc << "\n"
        << "    q_yaw: " << pm.q_yaw << "\n"
        << "    q_omega: " << pm.q_omega << "\n"
        << "    azimuth_optimization: " << (pm.azimuth_optimization ? "true" : "false") << "\n"
        << "    cosine_scaling: " << (pm.cosine_scaling ? "true" : "false") << "\n"
        << "    desaturate_and_discretize: " << (pm.desaturate_and_discretize ? "true" : "false") << "\n"
        << "    goal_pos_tolerance: 0.040\n"
        << "    goal_vel_tolerance: 0.050\n"
        << "    prediction_horizon_s: " << pm.prediction_horizon_s << "\n"
        << "    odom_frame: \"odom\"\n\n"
        << "swerve_sim_node:\n"
        << "  ros__parameters:\n"
        << "    sim_rate_hz: " << std::setprecision(1) << pm.control_rate_hz << "\n"
        << "    wheelbase: " << std::setprecision(3) << pm.wheelbase << "\n"
        << "    trackwidth: " << pm.trackwidth << "\n"
        << "    wheel_radius: " << pm.wheel_radius << "\n"
        << "    module_slew_rate: " << std::setprecision(1) << pm.module_slew_rate << "\n"
        << "    module_accel_lim: " << pm.module_accel_lim << "\n"
        << "    preset: \"" << (pm.preset == "custom" ? "scurve" : pm.preset) << "\"\n"
        << "    run_mode: \"" << pm.run_mode << "\"\n"
        << "    heading_mode: \"" << pm.heading_mode << "\"\n"
        << "    v_max: " << std::setprecision(3) << pm.v_max << "\n"
        << "    a_acc: " << pm.a_acc << "\n"
        << "    a_dec: " << pm.a_dec << "\n"
        << "    a_lat: " << pm.a_lat << "\n"
        << "    profile: \"" << pm.profile << "\"\n"
        << "    device_profile: \"" << pm.device_profile << "\"\n"
        << "    marker_stride: " << pm.marker_stride << "\n"
        << "    drive_gain: " << std::setprecision(3) << pm.drive_gain << "\n"
        << "    odom_pos_noise_std: " << pm.odom_pos_noise_std << "\n"
        << "    odom_vel_noise_std: " << pm.odom_vel_noise_std << "\n"
        << "    odom_yaw_noise_std: " << pm.odom_yaw_noise_std << "\n"
        << "    cmd_latency_ticks: " << pm.cmd_latency_ticks << "\n"
        << "    perturb_lat_m: " << std::setprecision(2) << pm.perturb_lat_m << "\n"
        << "    perturb_yaw_deg: " << std::setprecision(1) << pm.perturb_yaw_deg << "\n"
        << "    odom_frame: \"odom\"\n"
        << "    base_frame: \"base_link\"\n"
        << "    exit_on_goal: false\n";

    HttpResponse resp;
    resp.content_type = "application/x-yaml; charset=utf-8";
    resp.extra_headers = "Content-Disposition: attachment; filename=\"swerve_lqr_params.yaml\"\r\n";
    resp.body = oss.str();
    return resp;
  }

} // namespace swerve_lqr_web
