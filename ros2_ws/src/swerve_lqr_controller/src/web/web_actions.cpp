#include "swerve_web.hpp"

// ============================================================================
// Module: web_actions.cpp
// Purpose: Handles POST /api/action commands from the Web App (transport,
//          single-step, disturbance, X-Lock, custom spline waypoints, pose
//          teleport, manual teleop, live parameters, and device profiles).
// ============================================================================

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_type.hpp>
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace swerve_lqr_web
{

  namespace
  {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

    rcl_interfaces::msg::Parameter makeDoubleParam(const std::string &name, double v)
    {
      rcl_interfaces::msg::Parameter p;
      p.name = name;
      p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
      p.value.double_value = v;
      return p;
    }

    rcl_interfaces::msg::Parameter makeIntParam(const std::string &name, std::int64_t v)
    {
      rcl_interfaces::msg::Parameter p;
      p.name = name;
      p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
      p.value.integer_value = v;
      return p;
    }

    rcl_interfaces::msg::Parameter makeBoolParam(const std::string &name, bool v)
    {
      rcl_interfaces::msg::Parameter p;
      p.name = name;
      p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
      p.value.bool_value = v;
      return p;
    }

    rcl_interfaces::msg::Parameter makeStringParam(const std::string &name, const std::string &v)
    {
      rcl_interfaces::msg::Parameter p;
      p.name = name;
      p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
      p.value.string_value = v;
      return p;
    }

    HttpResponse jsonReply(bool ok, const std::string &msg, int status = 200)
    {
      HttpResponse r;
      r.status = status;
      r.status_text = (status == 200) ? "OK" : "Bad Request";
      r.body = std::string("{\"ok\":") + (ok ? "true" : "false") +
               ",\"message\":\"" + jsonEscape(msg) + "\"}";
      return r;
    }
  } // namespace

  void SwerveWebNode::sendCtrlParams(const std::vector<rcl_interfaces::msg::Parameter> &params)
  {
    if (params.empty() || !ctrl_set_client_ || !ctrl_set_client_->service_is_ready())
    {
      return;
    }
    auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    req->parameters = params;
    std::weak_ptr<WebSharedState> weak_state = shared_;
    ctrl_set_client_->async_send_request(
        req,
        [weak_state](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture fut)
        {
          auto st = weak_state.lock();
          if (!st)
            return;
          const auto resp = fut.get();
          for (const auto &r : resp->results)
          {
            if (!r.successful && !r.reason.empty())
            {
              std::lock_guard<std::mutex> lock(st->mutex);
              st->pushToastLocked("Controller rejected parameter: " + r.reason);
              break;
            }
          }
        });
  }

  void SwerveWebNode::sendSimParams(const std::vector<rcl_interfaces::msg::Parameter> &params)
  {
    if (params.empty() || !sim_set_client_ || !sim_set_client_->service_is_ready())
    {
      return;
    }
    auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    req->parameters = params;
    std::weak_ptr<WebSharedState> weak_state = shared_;
    sim_set_client_->async_send_request(
        req,
        [weak_state](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture fut)
        {
          auto st = weak_state.lock();
          if (!st)
            return;
          const auto resp = fut.get();
          for (const auto &r : resp->results)
          {
            if (!r.successful && !r.reason.empty())
            {
              std::lock_guard<std::mutex> lock(st->mutex);
              st->pushToastLocked(r.reason);
              break;
            }
          }
        });
  }

  void SwerveWebNode::callSetBool(
      const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr &client,
      bool value,
      const std::string &not_ready_err)
  {
    if (!client || !client->service_is_ready())
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(not_ready_err);
      return;
    }
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = value;
    std::weak_ptr<WebSharedState> weak_state = shared_;
    client->async_send_request(
        req,
        [weak_state](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture fut)
        {
          if (auto st = weak_state.lock())
          {
            const auto resp = fut.get();
            std::lock_guard<std::mutex> lock(st->mutex);
            st->pushToastLocked(resp->message);
          }
        });
  }

  void SwerveWebNode::callTrigger(
      const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &client,
      const std::string &not_ready_err,
      bool select_custom_on_ok)
  {
    if (!client || !client->service_is_ready())
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(not_ready_err);
      return;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    std::weak_ptr<WebSharedState> weak_state = shared_;
    client->async_send_request(
        req,
        [weak_state, select_custom_on_ok](
            rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut)
        {
          if (auto st = weak_state.lock())
          {
            const auto resp = fut.get();
            std::lock_guard<std::mutex> lock(st->mutex);
            st->pushToastLocked(resp->message);
            if (select_custom_on_ok && resp->success)
            {
              st->params.preset = "custom";
              ++st->param_rev;
              ++st->select_custom_seq;
            }
          }
        });
  }

  void SwerveWebNode::publishTeleportPose(double x, double y, double yaw_rad)
  {
    if (!init_pose_pub_)
      return;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_rad);

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    init_pose_pub_->publish(msg);
  }

  void SwerveWebNode::publishClickedWaypoint(double x, double y)
  {
    if (!clicked_pt_pub_)
      return;
    geometry_msgs::msg::PointStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.point.x = x;
    msg.point.y = y;
    msg.point.z = 0.0;
    clicked_pt_pub_->publish(msg);
  }

  void SwerveWebNode::publishManualTeleop(double vx, double vy, double omega)
  {
    if (!manual_vel_pub_)
      return;
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.angular.z = omega;
    manual_vel_pub_->publish(msg);
  }

  HttpResponse SwerveWebNode::handleActionJson(const std::string &body)
  {
    FlatJson j;
    std::string err;
    if (!parseFlatJsonObject(body, j, err))
    {
      return jsonReply(false, "Malformed JSON: " + err, 400);
    }

    const std::string action = j["action"].asString();
    if (action.empty())
    {
      return jsonReply(false, "Missing 'action' field", 400);
    }

    if (action == "toggle_play_pause")
    {
      bool should_reset = false;
      bool next_paused = true;
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        const auto &sim = shared_->sim;
        if (sim.valid && !sim.paused && sim.finished &&
            shared_->params.run_mode == "single" && !sim.manual_override)
        {
          should_reset = true;
        }
        else
        {
          next_paused = !sim.paused;
        }
      }
      if (should_reset)
      {
        callTrigger(reset_client_, "Simulator service /swerve_sim/reset not ready");
        return jsonReply(true, "Restarting completed run");
      }
      callSetBool(pause_client_, next_paused, "Simulator service /swerve_sim/set_paused not ready");
      return jsonReply(true, next_paused ? "Pausing simulation" : "Resuming simulation");
    }

    if (action == "set_paused")
    {
      const bool paused = j["paused"].asBool(true);
      callSetBool(pause_client_, paused, "Simulator service /swerve_sim/set_paused not ready");
      return jsonReply(true, paused ? "Pausing simulation" : "Resuming simulation");
    }
    if (action == "step")
    {
      callTrigger(step_client_, "Simulator service /swerve_sim/step not ready");
      return jsonReply(true, "Single-stepped simulation");
    }
    if (action == "reset")
    {
      callTrigger(reset_client_, "Simulator service /swerve_sim/reset not ready");
      return jsonReply(true, "Reset requested");
    }
    if (action == "stop")
    {
      callTrigger(stop_client_, "Simulator service /swerve_sim/stop not ready");
      return jsonReply(true, "Stopped and returned to standby");
    }
    if (action == "shutdown")
    {
      const std::string msg = "Shutting down ROS 2 processes...";
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->pushToastLocked(msg);
      }
      if (shutdown_client_ && shutdown_client_->service_is_ready())
      {
        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        shutdown_client_->async_send_request(req);
      }
      shutdown_countdown_ticks_.store(6);
      return jsonReply(true, msg);
    }
    if (action == "perturb")
    {
      callTrigger(perturb_client_, "Simulator service /swerve_sim/perturb not ready");
      return jsonReply(true, "Disturbance impulse requested");
    }
    if (action == "x_lock")
    {
      const bool locked = j["locked"].asBool(false);
      callSetBool(xlock_client_, locked, "Simulator service /swerve_sim/x_lock not ready");
      return jsonReply(true, locked ? "Engaging X-Lock" : "Releasing X-Lock");
    }
    if (action == "clear_trail")
    {
      callTrigger(clear_trail_client_, "Simulator service /swerve_sim/clear_trail not ready");
      return jsonReply(true, "Cleared trail");
    }
    if (action == "add_waypoint")
    {
      const double x = j["x"].asDouble(0.0);
      const double y = j["y"].asDouble(0.0);
      publishClickedWaypoint(x, y);
      const std::string msg = "Added custom waypoint (" + jsonNum(x, 2) + " m, " + jsonNum(y, 2) + " m)";
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(msg);
      return jsonReply(true, msg);
    }
    if (action == "pop_waypoint")
    {
      callTrigger(pop_wp_client_, "Simulator service /swerve_sim/pop_waypoint not ready");
      return jsonReply(true, "Undo waypoint requested");
    }
    if (action == "clear_waypoints")
    {
      callTrigger(clear_wp_client_, "Simulator service /swerve_sim/clear_waypoints not ready");
      return jsonReply(true, "Clear waypoints requested");
    }
    if (action == "apply_waypoints")
    {
      callTrigger(apply_wp_client_, "Simulator service /swerve_sim/apply_waypoints not ready", true);
      return jsonReply(true, "Apply custom spline requested");
    }
    if (action == "teleport")
    {
      const double x = j["x"].asDouble(0.0);
      const double y = j["y"].asDouble(0.0);
      const double yaw_deg = j["yaw_deg"].asDouble(0.0);
      publishTeleportPose(x, y, yaw_deg * kDegToRad);
      const std::string msg =
          "Teleported robot to (" + jsonNum(x, 2) + " m, " + jsonNum(y, 2) + " m, " + jsonNum(yaw_deg, 1) + "°)";
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(msg);
      return jsonReply(true, msg);
    }
    if (action == "teleop")
    {
      publishManualTeleop(j["vx"].asDouble(0.0), j["vy"].asDouble(0.0), j["omega"].asDouble(0.0));
      return jsonReply(true, "ok");
    }
    if (action == "set_param")
    {
      const std::string name = j["name"].asString();
      const std::string ptype = j["type"].asString("double");
      const bool to_ctrl = j["to_ctrl"].asBool(false);
      const bool to_sim = j["to_sim"].asBool(false);
      if (name.empty() || (!to_ctrl && !to_sim))
      {
        return jsonReply(false, "Invalid set_param target or name", 400);
      }

      rcl_interfaces::msg::Parameter p;
      if (ptype == "int")
        p = makeIntParam(name, j["value"].asInt(0));
      else if (ptype == "bool")
        p = makeBoolParam(name, j["value"].asBool(false));
      else if (ptype == "string")
        p = makeStringParam(name, j["value"].asString());
      else
        p = makeDoubleParam(name, j["value"].asDouble(0.0));

      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->applyParameterValueLocked(name, p.value);
        ++shared_->param_rev;
      }
      if (to_ctrl)
        sendCtrlParams({p});
      if (to_sim)
        sendSimParams({p});
      return jsonReply(true, "Updated parameter '" + name + "'");
    }
    if (action == "reset_ideal_plant")
    {
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->params.drive_gain = 1.0;
        shared_->params.cmd_latency_ticks = 0;
        shared_->params.odom_pos_noise_std = 0.0;
        shared_->params.odom_vel_noise_std = 0.0;
        shared_->params.odom_yaw_noise_std = 0.0;
        ++shared_->param_rev;
        shared_->pushToastLocked("Restored ideal HIL plant (k=1.00, 0 latency, 0 noise)");
      }
      sendSimParams({
          makeDoubleParam("drive_gain", 1.0),
          makeIntParam("cmd_latency_ticks", 0),
          makeDoubleParam("odom_pos_noise_std", 0.0),
          makeDoubleParam("odom_vel_noise_std", 0.0),
          makeDoubleParam("odom_yaw_noise_std", 0.0),
      });
      return jsonReply(true, "Restored ideal HIL plant");
    }
    if (action == "flip_perturb")
    {
      double lat = 0.0, yaw = 0.0;
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->params.perturb_lat_m = -shared_->params.perturb_lat_m;
        shared_->params.perturb_yaw_deg = -shared_->params.perturb_yaw_deg;
        lat = shared_->params.perturb_lat_m;
        yaw = shared_->params.perturb_yaw_deg;
        ++shared_->param_rev;
      }
      sendSimParams({makeDoubleParam("perturb_lat_m", lat), makeDoubleParam("perturb_yaw_deg", yaw)});
      const std::string msg = "Flipped disturbance impulse -> " + jsonNum(lat, 2) + " m, " + jsonNum(yaw, 1) + " deg";
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(msg);
      return jsonReply(true, msg);
    }
    if (action == "apply_device_profile")
    {
      const std::string prof_str = j["profile"].asString("auto");
      const auto kind = swerve_lqr::parseDeviceKind(prof_str);
      const auto &spec = swerve_lqr::deviceProfileSpec(kind);

      bool bumpers = true, lidar = true, camera = true, imu = true;
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->params.device_profile = prof_str;
        shared_->params.prediction_horizon_s = spec.prediction_horizon_s;
        shared_->params.marker_stride = spec.marker_stride;
        shared_->params.urdf_compute = spec.urdf_compute;
        shared_->params.urdf_detail = spec.urdf_detail;
        bumpers = shared_->params.urdf_bumpers;
        lidar = shared_->params.urdf_lidar;
        camera = shared_->params.urdf_camera;
        imu = shared_->params.urdf_imu;
        ++shared_->param_rev;
      }

      sendCtrlParams({makeDoubleParam("prediction_horizon_s", spec.prediction_horizon_s)});
      sendSimParams({
          makeStringParam("device_profile", prof_str),
          makeIntParam("marker_stride", spec.marker_stride),
      });

      std::string urdf_msg;
      reloadUrdfViaXacro(spec.urdf_compute, spec.urdf_detail, bumpers, lidar, camera, imu, urdf_msg);
      const std::string msg =
          std::string("Applied ") + spec.display_name + " profile (horizon=" +
          jsonNum(spec.prediction_horizon_s, 1) + "s, URDF=" + spec.urdf_compute + "/" + spec.urdf_detail + ")";
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->pushToastLocked(msg);
      return jsonReply(true, msg);
    }
    if (action == "reload_urdf")
    {
      std::string msg;
      const bool ok = reloadUrdfViaXacro(
          j["compute_platform"].asString("jetson"),
          j["detail_level"].asString("full"),
          j["enable_bumpers"].asBool(true),
          j["enable_lidar"].asBool(true),
          j["enable_camera"].asBool(true),
          j["enable_imu"].asBool(true),
          msg);
      if (!ok)
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->pushToastLocked(msg);
      }
      return jsonReply(ok, msg, ok ? 200 : 400);
    }
    if (action == "sync_params")
    {
      ctrl_sync_done_ = false;
      sim_sync_done_ = false;
      requestInitialSync();
      return jsonReply(true, "Requested parameter sync from ROS 2 nodes");
    }

    return jsonReply(false, "Unknown action '" + action + "'", 400);
  }

} // namespace swerve_lqr_web
